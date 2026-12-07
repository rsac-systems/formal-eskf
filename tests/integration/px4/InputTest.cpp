// SPDX-License-Identifier: BSD-3-Clause
#include "FormalEskf.hpp"
#include "ModuleTest.hpp"

#include <array>
#include <cmath>
#include <px4_platform_common/param.h>
#include <vehicle_air_data/VehicleAirData.hpp>

namespace formal_eskf::testing
{
namespace
{
// Only the IMU cadence is automatic. Each test publishes its own aiding/context
// events so an unrelated sensor cannot make admission or initialization succeed.
class InputFixture
{
public:
    InputFixture()
    {
        expect(filter.init(), "initialize the real module");
        imu.delta_angle_dt = imu.delta_velocity_dt = 4000;
        imu.delta_velocity[2] = -0.0392266f;
        imu.accel_device_id = 41;
        imu.gyro_device_id = 43;
        imu.accel_calibration_count = 17;
        imu.gyro_calibration_count = 19;
        step();
        expect(filter.m_session.initialized(), "seed through uORB and Run");
    }

    void step()
    {
        imu.timestamp_sample += 4000;
        imu.timestamp = imu.timestamp_sample + 500;
        clock_us = imu.timestamp_sample + 700;
        expect(publication.publish(imu), "publish an IMU interval");
        filter.Run();
        expect(!filter.m_session.fault(), "input processing retains a valid session");
    }

    FormalEskf filter;
    vehicle_imu_s imu{.timestamp_sample = clock_us};
    uORB::Publication<vehicle_imu_s> publication{ORB_ID(vehicle_imu)};
};

void set_qnh(float hpa)
{
    expect(param_set_no_notification(param_find("SENS_BARO_QNH"), &hpa) == 0, "set producer QNH in hPa");
}
} // namespace

void input_imu()
{
    InputFixture test;
    auto & session = test.filter.m_session;
    test.imu.delta_angle_dt = 3800;
    test.imu.delta_velocity_dt = 4200;
    std::array const angles{0.000125f, -0.00025f, 0.0005f};
    std::array const velocities{0.001f, -0.002f, -0.04f};
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        test.imu.delta_angle[axis] = angles[axis];
        test.imu.delta_velocity[axis] = velocities[axis];
    }
    test.step();
    auto const * interval = session.imu_history().latest();
    expect(interval != nullptr, "a real interval was admitted");
    if (interval == nullptr)
    {
        return;
    }
    auto const endpoint = test.imu.timestamp_sample;
    auto const & sample = interval->sample;
    expect(interval->time_us == endpoint && interval->arrival_time_us == endpoint + 700 &&
               sample.angular_period_us == 3800 && sample.acceleration_period_us == 4200 &&
               sample.source.accelerometer_id == 41 && sample.source.gyroscope_id == 43 &&
               sample.source.accelerometer_calibration == 17 && sample.source.gyroscope_calibration == 19,
           "actual ingress preserves separate durations, source counters and sample/receipt clocks");
    auto const rates = sample.mean_rates();
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        expect(sample.delta_angle_b(axis) == double(angles[axis]) &&
                   sample.delta_velocity_b(axis) == double(velocities[axis]) &&
                   std::abs(rates.angular_rate_b(axis) - double(angles[axis]) / 0.0038) < 1e-12 &&
                   std::abs(rates.specific_force_b(axis) - double(velocities[axis]) / 0.0042) < 1e-12,
               "FRD axes/signs survive once and each increment uses its own duration");
    }
    expect(session.output_predictor().current().time_us == endpoint && session.fusion_time_us() < endpoint,
           "current propagation consumes the real endpoint before delayed prediction");

    test.imu.delta_angle_dt = test.imu.delta_velocity_dt = 4000;
    for (unsigned i = 0; i < 53; ++i)
    {
        test.step();
    }
    expect(session.fusion_time_us() == endpoint && session.statistics().predictions == 1,
           "the same first interval reaches delayed prediction exactly once at history fill");
    auto const & delayed = session.imu_history().m_samples.get_oldest().sample;
    expect(delayed.time_us == endpoint && delayed.angular_period_us == 3800 && delayed.acceleration_period_us == 4200,
           "delaying does not overwrite the original per-sensor periods");
}

void input_gnss()
{
    InputFixture test;
    uORB::Publication<sensor_gps_s> publication{ORB_ID(vehicle_gps_position)};
    sensor_gps_s gps{};
    gps.device_id = 0; // Valid selected/blended stream, no invented physical device.
    gps.fix_type = 3;
    gps.satellites_used = 12;
    gps.latitude_deg = 25.125;
    gps.longitude_deg = -121.5;
    gps.altitude_ellipsoid_m = 135.;
    gps.altitude_msl_m = 88.;
    gps.vel_n_m_s = 1.25f;
    gps.vel_e_m_s = -2.5f;
    gps.vel_d_m_s = .125f;
    gps.hdop = 3.f;
    gps.vdop = 4.f;
    gps.eph = .75f;
    gps.epv = 1.25f;
    gps.s_variance_m_s = .5f;
    gps.vel_ned_valid = true;
    gps.spoofing_state = sensor_gps_s::SPOOFING_STATE_MULTIPLE;
    gps.timestamp_sample = test.imu.timestamp_sample + 4000;
    gps.timestamp = gps.timestamp_sample + 300;
    gps.time_utc_usec = 1700000000000000ULL;
    expect(publication.publish(gps), "publish distinct GNSS metadata through the selected topic");
    test.step();
    auto & session = test.filter.m_session;
    expect(session.m_observations.entries()[0] == 1, "selected GNSS with physical ID zero is admitted");
    for (unsigned i = 0; i < 53; ++i)
    {
        test.step();
    }
    auto const & selected = session.gnss_state().input;
    auto const & sample = selected.sample;
    expect(selected.time_us == gps.timestamp_sample - 2000 && selected.arrival_time_us == gps.timestamp_sample + 700 &&
               sample.stamp.time_us == gps.timestamp_sample && sample.stamp.source.device_id == 0 &&
               sample.stamp.source.logical_stream_id != 0 && sample.latitude_deg == 25.125 &&
               sample.longitude_deg == -121.5 && sample.altitude_msl_m == 88. && sample.altitude_ellipsoid_m == 135. &&
               sample.velocity_n(0) == 1.25 && sample.velocity_n(1) == -2.5 && sample.velocity_n(2) == .125,
           "buffered GNSS preserves degrees, distinct height datums and NED velocities without UTC substitution");
    formal_eskf::runtime::GnssQualitySample<FormalEskf::backend_type> quality;
    expect(succeeded(session.gnss_quality_sample(quality)) && quality.pdop == 5. &&
               quality.horizontal_accuracy == .75 && quality.vertical_accuracy == 1.25 &&
               quality.speed_accuracy == .5 && quality.spoofed,
           "the actual selected sample supplies hypot PDOP and standard deviations, not variances");
    expect(session.m_gnss_quality_evaluated && session.gnss_state().quality_result.failures.pdop &&
               session.gnss_state().quality_result.failures.spoofed && session.m_height_datum.separation_m() == 47.,
           "real quality evaluation sees both failure causes and height datum uses ellipsoid minus MSL");

    // Velocity validity must stop quality admission; other spoof states are not MULTIPLE.
    gps.timestamp_sample = test.imu.timestamp_sample + 4000;
    gps.timestamp = gps.timestamp_sample + 300;
    gps.vel_ned_valid = false;
    gps.spoofing_state = sensor_gps_s::SPOOFING_STATE_INDICATED;
    expect(publication.publish(gps), "publish unavailable velocity");
    test.step();
    for (unsigned i = 0; i < 53; ++i)
    {
        test.step();
    }
    expect(!session.gnss_state().input.sample.spoofed && !session.gnss_state().input.sample.velocity_valid &&
               session.gnss_state().sample.time_us == 0 &&
               session.m_gnss_selection == FormalEskf::session_type::QualitySelection::velocity_unavailable,
           "invalid velocity cannot be reused as fresh qualification and INDICATED is not MULTIPLE");
}

void input_magnetic()
{
    InputFixture test;
    uORB::Publication<vehicle_magnetometer_s> publication{ORB_ID(vehicle_magnetometer)};
    vehicle_magnetometer_s mag{};
    mag.device_id = 301;
    mag.calibration_count = 7;
    mag.magnetometer_ga[0] = .125f;
    mag.magnetometer_ga[1] = -.25f;
    mag.magnetometer_ga[2] = .5f;
    auto & session = test.filter.m_session;
    for (unsigned revision = 0; revision < 2; ++revision)
    {
        mag.timestamp_sample = test.imu.timestamp_sample + 4000;
        mag.timestamp = mag.timestamp_sample + 500;
        expect(publication.publish(mag), "publish body-FRD magnetic field");
        test.step();
        for (unsigned i = 0; i < 53; ++i)
        {
            test.step();
        }
        auto const & input = session.magnetic_state().input;
        expect(input.sample.stamp.time_us == mag.timestamp_sample && input.time_us == mag.timestamp_sample - 2000 &&
                   input.sample.stamp.source.device_id == mag.device_id &&
                   input.sample.stamp.source.calibration_count == mag.calibration_count &&
                   input.sample.field_b(0) == 12.5 && input.sample.field_b(1) == -25. && input.sample.field_b(2) == 50.,
               "actual delayed selection retains provenance and converts gauss to microtesla exactly once");
        ++mag.device_id;
        ++mag.calibration_count;
    }
    expect(session.m_observations.magnetic_generation() == 2, "changed magnetic source starts one new generation");
}

void input_air_data()
{
    InputFixture test;
    float const rate_hz = 20.f;
    expect(param_set_no_notification(param_find("SENS_BARO_RATE"), &rate_hz) == 0,
           "select the pinned 20 Hz producer rate");
    sensors::VehicleAirData producer;
    uORB::Publication<sensor_baro_s> publication{ORB_ID(sensor_baro)};
    uORB::Subscription output{ORB_ID(vehicle_air_data)};
    sensor_baro_s pressure{};
    pressure.device_id = 401;
    pressure.pressure = 95000.f;
    pressure.temperature = 15.f;
    vehicle_air_data_s first{};
    auto & session = test.filter.m_session;
    for (float qnh : {1013.25f, 1000.f})
    {
        set_qnh(qnh);
        producer.ParametersUpdate(true);
        vehicle_air_data_s actual{};
        unsigned received = 0;
        for (unsigned i = 0; i < 80; ++i)
        {
            // Preserve the real producer's stuck-sensor detection: small deterministic pressure variation.
            pressure.pressure = 95000.f + float(i % 2);
            pressure.timestamp_sample = test.imu.timestamp_sample + 4000;
            pressure.timestamp = pressure.timestamp_sample + 300;
            clock_us = pressure.timestamp_sample + 700;
            expect(publication.publish(pressure), "publish pressure in Pa to the real VehicleAirData producer");
            producer.Run();
            bool const updated = output.update(&actual);
            test.step();
            if (updated)
            {
                ++received;
                expect(session.m_observations.entries()[2] > 0,
                       "fresh producer output is pending in the delayed queue");
                if (session.m_observations.entries()[2] != 0)
                {
                    auto const & queued = session.m_observations.m_barometer.get_newest();
                    expect(queued.sample.altitude_m == double(actual.baro_alt_meter) &&
                               queued.sample.stamp.time_us == actual.timestamp_sample &&
                               queued.sample.stamp.source.device_id == actual.baro_device_id &&
                               queued.sample.stamp.source.calibration_count == actual.calibration_count,
                           "module admits the producer altitude once without using pressure as another height");
                }
            }
        }
        // Independent double-precision standard-atmosphere oracle. Float PX4
        // pow/subtraction has centimetre-scale rounding; 2 cm catches unit/sign errors.
        double const expected =
            288.15 / .0065 *
            (1. - std::pow(double(actual.baro_pressure_pa) / (double(qnh) * 100.), .0065 * 287.1 / 9.80665));
        // 320 ms at 20 Hz, quantized onto 4 ms callbacks: six or seven publications.
        expect(received >= 6 && received <= 7 && actual.baro_device_id == 401 && actual.baro_pressure_pa >= 95000.f &&
                   actual.baro_pressure_pa <= 95001.f && std::abs(double(actual.baro_alt_meter) - expected) < .02 &&
                   actual.timestamp_sample < actual.timestamp,
               "real PX4 pressure/QNH producer supplies metres and the original averaged sample epoch");
        if (qnh == 1013.25f)
        {
            first = actual;
        }
        else
        {
            expect(actual.baro_alt_meter < first.baro_alt_meter &&
                       actual.calibration_count == first.calibration_count &&
                       session.m_observations.barometer_generation() == 1 && session.resets().height_count == 0 &&
                       session.navigation_origin().time_us == 0,
                   "QNH change changes the supplied height but invents no source calibration or origin reset");
        }
    }
}

void input_context()
{
    InputFixture test;
    auto & history = test.filter.m_session.m_observations;
    uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
    uORB::Publication<vehicle_status_s> vehicle_pub{ORB_ID(vehicle_status)};
    vehicle_land_detected_s land{};
    land.landed = land.at_rest = true;
    vehicle_status_s vehicle{};
    vehicle.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
    vehicle.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
    expect(land_pub.publish(land) && vehicle_pub.publish(vehicle), "publish unknown timestamp context");
    test.step();
    auto context = history.m_context.get_newest().context();
    expect(!context.land.known && !context.vehicle.known,
           "zero timestamps cannot grant rest or vehicle-mode knowledge");

    land.timestamp = test.imu.timestamp_sample + 4000;
    vehicle.timestamp = land.timestamp + 100000;
    expect(land_pub.publish(land) && vehicle_pub.publish(vehicle), "publish independent land and future status epochs");
    test.step();
    context = history.m_context.get_newest().context();
    expect(context.time_us == test.imu.timestamp_sample && context.land.time_us == land.timestamp &&
               context.land.known && context.land.at_rest && !context.vehicle.known,
           "known-at IMU time preserves valid land provenance without adopting a future status");

    vehicle.timestamp = test.imu.timestamp_sample + 4000;
    expect(vehicle_pub.publish(vehicle), "publish a current status without refreshing land");
    test.step();
    context = history.m_context.get_newest().context();
    expect(context.land.time_us == land.timestamp && context.vehicle.time_us == vehicle.timestamp &&
               context.vehicle.known && context.vehicle.armed && context.vehicle.fixed_wing,
           "independent status receipt does not refresh land time and preserves mode fields");
    for (unsigned i = 0; i < 750; ++i)
    {
        test.step();
    }
    context = history.lookup_context(test.imu.timestamp_sample, 3000000);
    expect(!context.land.known && !context.vehicle.known && context.land.time_us == land.timestamp &&
               context.vehicle.time_us == vehicle.timestamp,
           "at the source age boundary both permissions expire without rewriting producer provenance");
}
} // namespace formal_eskf::testing
