// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
using Quality = runtime::GnssQualityDecision;

// Real selected stream plus independent historical rest/air context. This
// fixture never sets qualification, a fusion verdict, or navigation readiness.
class GnssFixture
{
public:
    GnssFixture()
    {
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

    void step(bool send)
    {
        auto const epoch = input.imu.timestamp_sample + 4000;
        land.timestamp = epoch;
        expect(land_pub.publish(land), "publish actual historical motion context");
        if (send)
        {
            gps.timestamp = gps.timestamp_sample = epoch;
            expect(gps_pub.publish(gps), "publish the selected GNSS stream");
        }
        // Keep heading aid on separate raw epochs from GNSS, exposing each GNSS transaction.
        if (magnetic && !send)
        {
            vehicle_magnetometer_s mag{};
            mag.timestamp = mag.timestamp_sample = epoch;
            mag.device_id = 301;
            mag.magnetometer_ga[0] = .22f;
            mag.magnetometer_ga[2] = .43f;
            expect(mag_pub.publish(mag), "publish real heading observations");
        }
        input.step();
        expect(!input.filter.m_session.fault(), "GNSS quality rejection is not a terminal IMU/numerical fault");
    }

    void advance(unsigned milliseconds)
    {
        for (unsigned i = 0; i < milliseconds / 4; ++i)
        {
            step(++ticks % 13 == 0); // 52 ms, below the 20 Hz input ceiling.
        }
    }

    void qualify()
    {
        advance(13000);
        auto const & result = input.filter.m_session.gnss_state().quality_result;
        expect(result.qualified && result.decision == Quality::accepted,
               "real samples satisfy the original ten-second initial quality interval");
    }

    void drain()
    {
        for (unsigned i = 0; i < 53; ++i)
        {
            step(false);
        }
    }

    void select_at(std::uint64_t sample_time)
    {
        while (input.imu.timestamp_sample + 4000 < sample_time)
        {
            step(false);
        }
        expect(input.imu.timestamp_sample + 4000 == sample_time, "selected sample lies on a real IMU boundary");
        step(true);
        drain();
        auto const & session = input.filter.m_session;
        expect(session.fusion_time_us() == sample_time &&
                   session.gnss_state().input.sample.stamp.time_us == sample_time,
               "quality consumes the intended sample at the independently scheduled delayed boundary");
    }

    void navigate()
    {
        magnetic = true;
        qualify();
        advance(2000);
        auto const & session = input.filter.m_session;
        expect(session.navigation_frame().initialized() && session.heading_aligned() &&
                   session.m_gnss.lifecycle.state().horizontal_position.active &&
                   session.m_gnss.lifecycle.state().velocity.active && session.m_gnss.corrections > 0,
               "real samples establish navigation and continuing GNSS corrections");
    }

    ImuFixture input;
    sensor_gps_s gps{};
    vehicle_land_detected_s land{};
    unsigned ticks{};
    bool magnetic{};
    uORB::Publication<vehicle_magnetometer_s> mag_pub{ORB_ID(vehicle_magnetometer)};
    uORB::Publication<sensor_gps_s> gps_pub{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
};

std::array<bool, 10> failures(FormalEskf::session_type const & session)
{
    auto const & f = session.gnss_state().quality_result.failures;
    return {f.satellites,       f.pdop,           f.horizontal_accuracy, f.vertical_accuracy, f.speed_accuracy,
            f.horizontal_drift, f.vertical_drift, f.horizontal_speed,    f.vertical_speed,    f.spoofed};
}
} // namespace

void gnss_quality_check(GnssCheck check, bool enabled)
{
    auto const bit = static_cast<unsigned>(check);
    std::int32_t const mask = enabled ? (1 << bit) : 0;
    expect(bit < 10 && param_set_no_notification(param_find("FESKF_GPS_CHECK"), &mask) == 0,
           "select exactly the quality policy under test");
    GnssFixture test;
    test.qualify();
    auto & session = test.input.filter.m_session;
    for (unsigned tick = 0; tick < 1000; ++tick)
    {
        bool const send = ++test.ticks % 13 == 0;
        if (send)
        {
            switch (check)
            {
            case GnssCheck::satellites:
                test.gps.satellites_used = 5;
                break;
            case GnssCheck::pdop:
                // Each component is below 2.5; only their norm fails the PDOP bound.
                test.gps.hdop = test.gps.vdop = 1.8f;
                break;
            case GnssCheck::horizontal_accuracy:
                test.gps.eph = 4.f;
                break;
            case GnssCheck::vertical_accuracy:
                test.gps.epv = 6.f;
                break;
            case GnssCheck::speed_accuracy:
                test.gps.s_variance_m_s = .6f;
                break;
            case GnssCheck::horizontal_drift:
                test.gps.latitude_deg += .000001;
                break;
            case GnssCheck::vertical_drift:
                test.gps.altitude_msl_m += .1;
                test.gps.altitude_ellipsoid_m += .1;
                break;
            case GnssCheck::horizontal_speed:
                test.gps.vel_n_m_s = .8f;
                break;
            case GnssCheck::vertical_speed:
                test.gps.vel_d_m_s = 1.6f;
                break;
            case GnssCheck::spoofed:
                test.gps.spoofing_state = sensor_gps_s::SPOOFING_STATE_MULTIPLE;
                break;
            }
        }
        test.step(send);
    }
    auto const actual = failures(session);
    for (unsigned i = 0; i < actual.size(); ++i)
    {
        expect(actual[i] == (i == bit), "real selected samples raise exactly the intended independent quality failure");
    }
    auto const & result = session.gnss_state().quality_result;
    expect(result.qualified && result.decision == (enabled ? Quality::rejected : Quality::accepted),
           "disabled check remains diagnostic but cannot revoke quality; historical initial qualification is retained");
    test.input.filter.publish_status(clock_us);
    int const subscription = orb_subscribe(ORB_ID(estimator_status));
    estimator_status_s status{};
    expect(subscription >= 0 && orb_copy(ORB_ID(estimator_status), subscription, &status) == 0 &&
               status.gps_check_fail_flags == (1U << (bit + 1)),
           "wire failure bits retain PX4's fix-bit offset independently of check enablement");
    if (subscription >= 0)
    {
        orb_unsubscribe(subscription);
    }

    if (bit >= 5 && bit <= 8)
    {
        test.land.landed = test.land.at_rest = false;
        test.advance(1000);
        expect(!session.gnss_state().quality_result.drift_valid && !failures(session)[bit],
               "actual in-air context clears stationary checks without hiding a hard velocity limit");
    }
}

void gnss_quality_initial()
{
    GnssFixture test;
    auto const first = test.input.imu.timestamp_sample + 4000;
    test.select_at(first);
    auto & session = test.input.filter.m_session;
    expect(!session.gnss_state().quality_result.qualified && session.gnss_state().quality_result.last_fail_us == first,
           "first real passing sample establishes the initial health epoch");
    test.select_at(first + 10000000);
    expect(!session.gnss_state().quality_result.qualified &&
               session.gnss_state().quality_result.decision == Quality::waiting,
           "exactly ten seconds is not enough for initial qualification");
    test.select_at(first + 10240000);
    expect(session.gnss_state().quality_result.qualified &&
               session.gnss_state().quality_result.decision == Quality::accepted,
           "a genuinely later selected sample completes initial qualification");
}

void gnss_quality_recovery()
{
    GnssFixture test;
    test.qualify();
    auto & session = test.input.filter.m_session;
    test.gps.satellites_used = 5;
    test.advance(1000);
    test.drain();
    auto const failure_time = session.gnss_state().quality_result.last_fail_us;
    expect(session.gnss_state().quality_result.decision == Quality::rejected,
           "real rejected sample establishes the recovery epoch");
    test.gps.satellites_used = 12;
    test.select_at(failure_time + 1000000);
    expect(session.gnss_state().quality_result.decision == Quality::waiting &&
               session.gnss_state().quality_result.last_fail_us == failure_time,
           "exactly one second after failure is still waiting, not recovered");
    test.select_at(failure_time + 1000000 + 240000);
    expect(session.gnss_state().quality_result.decision == Quality::accepted &&
               session.gnss_state().quality_result.qualified,
           "a later genuine check recovers without repeating the initial ten-second qualification");
}

void gnss_mandatory(GnssInvalid kind)
{
    std::int32_t const mask = 0;
    expect(param_set_no_notification(param_find("FESKF_GPS_CHECK"), &mask) == 0,
           "disable every optional quality check");
    GnssFixture test;
    test.qualify();
    test.drain();
    auto & session = test.input.filter.m_session;
    auto const last_pass = session.gnss_state().quality_result.last_pass_us;
    auto const prior_sample = session.gnss_state().input.time_us;
    auto const corrections = session.m_gnss.corrections;
    switch (kind)
    {
    case GnssInvalid::fix:
        test.gps.fix_type = 2;
        break;
    case GnssInvalid::velocity_unavailable:
        test.gps.vel_ned_valid = false;
        break;
    case GnssInvalid::latitude:
        test.gps.latitude_deg = 91.;
        break;
    case GnssInvalid::dop:
        test.gps.hdop = -1.f;
        break;
    case GnssInvalid::nonfinite_accuracy:
        test.gps.eph = std::numeric_limits<float>::quiet_NaN();
        break;
    case GnssInvalid::negative_accuracy:
        test.gps.s_variance_m_s = -1.f;
        break;
    case GnssInvalid::nonfinite_velocity:
        test.gps.vel_n_m_s = std::numeric_limits<float>::infinity();
        break;
    }

    test.advance(600);
    expect(session.gnss_state().input.time_us > prior_sample &&
               session.gnss_state().quality_result.last_pass_us <= last_pass &&
               session.m_gnss.corrections == corrections,
           "new malformed selected data cannot refresh health or corrections with every optional check disabled");
    if (kind == GnssInvalid::fix)
    {
        expect(session.gnss_state().quality_result.invalid_fix &&
                   session.gnss_state().quality_result.decision == Quality::rejected,
               "mandatory fix rejection remains independent of the optional mask");
    }
    else if (kind == GnssInvalid::latitude || kind == GnssInvalid::dop)
    {
        expect(!session.gnss_state().metadata_valid,
               "malformed geographic/DOP metadata is not relabelled as a bad fix");
    }
    else if (kind == GnssInvalid::velocity_unavailable)
    {
        expect(session.m_gnss_selection == FormalEskf::session_type::QualitySelection::velocity_unavailable,
               "missing receiver velocity has its own skipped-selection reason");
    }
    else
    {
        expect(session.gnss_state().quality_result.decision == Quality::rejected &&
                   !succeeded(session.gnss_state().quality_result.status),
               "mandatory nonfinite/negative consumed numbers retain numerical rejection");
    }
}

void gnss_source_recovery()
{
    GnssFixture test;
    test.navigate();
    test.drain();
    auto & session = test.input.filter.m_session;
    auto const generation = session.m_observations.gnss_generation();
    auto const corrections = session.m_gnss.corrections;
    test.gps.device_id = 202;
    test.gps.fix_type = 2;
    test.advance(1000);
    expect(session.m_observations.gnss_generation() == generation && session.m_gnss.device_id == 202 &&
               session.gnss_state().quality_result.qualified &&
               session.gnss_state().quality_result.decision == Quality::rejected &&
               session.m_gnss.corrections == corrections,
           "bad receiver replacement retains logical-stream history but cannot borrow old quality permission");

    test.gps.device_id = 0;
    test.gps.fix_type = 3;
    test.advance(1600);
    expect(session.m_observations.gnss_generation() == generation && session.m_gnss.device_id == 0 &&
               session.gnss_state().quality_result.decision == Quality::accepted &&
               session.m_gnss.corrections > corrections,
           "upstream blended zero ID recovers by ordinary health checks without a ten-second restart");

    // One receiver period permits admission while older packets remain delayed.
    for (unsigned i = 0; i < 13; ++i)
    {
        test.step(false);
    }
    auto const pending = session.m_observations.entries()[0];
    expect(pending > 0, "logical replacement starts with actual old-generation packets still queued");
    auto replacement = FormalEskf::decode_gnss(test.gps);
    replacement.stamp.time_us = test.input.imu.timestamp_sample;
    replacement.stamp.source.logical_stream_id += 1;
    session.receive_gnss(replacement, clock_us);
    expect(session.m_admissions[0].result.decision ==
               FormalEskf::session_type::observation_history_type::Admission::queued,
           "explicit owner-boundary fixture admits a genuinely different logical stream");
    expect(session.m_observations.gnss_generation() == generation + 1 &&
               session.m_admissions[0].result.source_discarded == pending && session.m_observations.entries()[0] == 1,
           "logical replacement discards every old queued packet and retains only the new generation");
    test.drain();
    expect(session.m_gnss.generation == generation + 1 && !session.gnss_state().quality_result.qualified &&
               session.gnss_state().quality_result.decision == Quality::waiting,
           "selected replacement cannot inherit the old qualification latch or active sessions");
}

void gnss_group_rejection(bool reject_position)
{
    GnssFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.advance(400);
    test.drain();
    auto & session = test.input.filter.m_session;
    using Group = FormalEskf::session_type::Group;
    using Outcome = runtime::FusionDiagnostic::Outcome;
    auto const prior_position = session.report(Group::gnss_position).last_correction_us;
    auto const prior_velocity = session.report(Group::gnss_velocity).last_correction_us;
    auto const prior_height = session.report(Group::gnss_height).last_correction_us;
    if (reject_position)
    {
        test.gps.latitude_deg += .01;
        test.gps.vel_n_m_s = .1f;
    }
    else
    {
        test.gps.vel_n_m_s = 30.f;
    }

    auto const epoch = test.input.imu.timestamp_sample + 4000;
    test.step(true);
    test.drain();
    auto const & position = session.report(Group::gnss_position);
    auto const & velocity = session.report(Group::gnss_velocity);
    auto const & height = session.report(Group::gnss_height);
    expect(session.gnss_state().quality_result.decision == Quality::accepted && position.epoch.raw_time_us == epoch &&
               velocity.epoch.raw_time_us == epoch && height.epoch.raw_time_us == epoch &&
               velocity.epoch.order < position.epoch.order && position.epoch.order < height.epoch.order,
           "one real selected quality-accepted event reaches ordered velocity, position and height evaluations");
    expect(position.outcome == (reject_position ? Outcome::rejected : Outcome::corrected) &&
               velocity.outcome == (reject_position ? Outcome::corrected : Outcome::rejected) &&
               height.outcome == Outcome::corrected && height.last_correction_us > prior_height &&
               (reject_position
                    ? (position.last_correction_us == prior_position && velocity.last_correction_us > prior_velocity)
                    : (velocity.last_correction_us == prior_velocity && position.last_correction_us > prior_position)),
           "a rejected group cannot undo the preceding correction or block an independent later group");
}

void gnss_late_failure()
{
    GnssFixture test;
    test.navigate();
    test.drain();
    auto & session = test.input.filter.m_session;
    using Group = FormalEskf::session_type::Group;
    using Outcome = runtime::FusionDiagnostic::Outcome;
    auto const height_before = session.report(Group::gnss_height).last_correction_us;
    auto const corrections = session.m_gnss.corrections;
    auto const epoch = test.input.imu.timestamp_sample + 4000;
    test.gps.vel_n_m_s = .1f;
    test.step(true);
    for (unsigned i = 0; i < 52; ++i)
    {
        test.step(false);
    }

    // Explicit corruption: positive diagonals but an indefinite position block.
    // This tests failure containment, not admission of a valid PSD covariance.
    session.m_covariance = FormalEskf::covariance_type::identity();
    session.m_covariance(0, 1) = session.m_covariance(1, 0) = 3.;
    auto const prior_velocity = session.state().v_n;
    auto const position_counts = session.report(Group::gnss_position).counts;
    test.input.step();
    auto const & velocity = session.report(Group::gnss_velocity);
    auto const & position = session.report(Group::gnss_position);
    expect(session.fault() && velocity.epoch.raw_time_us == epoch && position.epoch.raw_time_us == epoch &&
               velocity.outcome == Outcome::corrected && position.outcome == Outcome::failed && position.gate_valid &&
               position.test_ratio[0] < 1 && position.test_ratio[1] < 1 &&
               position.counts.attempts == position_counts.attempts + 1 &&
               position.counts.failed == position_counts.failed + 1 &&
               position.counts.corrected == position_counts.corrected && velocity.epoch.order < position.epoch.order &&
               session.m_gnss.corrections == corrections + 1 &&
               session.report(Group::gnss_height).last_correction_us == height_before &&
               session.state().v_n(0) != prior_velocity(0),
           "a late position solve failure preserves the real earlier velocity commit and stops later height work");
}

void gnss_noise(float position_sigma, float velocity_sigma, bool rotating)
{
    if (rotating)
    {
        char const * const names[] = {"FESKF_IMU_POS_X", "FESKF_IMU_POS_Y", "FESKF_IMU_POS_Z",
                                      "FESKF_GPS_POS_X", "FESKF_GPS_POS_Y", "FESKF_GPS_POS_Z"};
        float const positions[] = {.25f, -.125f, .375f, 1.f, .5f, -.25f};
        for (unsigned i = 0; i < 6; ++i)
        {
            expect(param_set_no_notification(param_find(names[i]), &positions[i]) == 0,
                   "configure distinct body-FRD antenna and IMU points through PX4 parameters");
        }
        std::int32_t const gravity = 0;
        expect(param_set_no_notification(param_find("FESKF_GRAV_EN"), &gravity) == 0,
               "exclude later gravity corrections from the geometry reset oracle");
    }
    std::int32_t const checks = 0;
    expect(param_set_no_notification(param_find("FESKF_GPS_CHECK"), &checks) == 0,
           "isolate measurement noise from optional receiver-accuracy rejection");
    GnssFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.advance(2000);
    auto & session = test.input.filter.m_session;
    uORB::Publication<parameter_update_s> notification{ORB_ID(parameter_update)};
    auto request = [&](std::int32_t mask)
    {
        expect(param_set_no_notification(param_find("FESKF_GPS_CTRL"), &mask) == 0,
               "request actual live GNSS fusion selection");
        parameter_update_s update{};
        update.timestamp = clock_us;
        expect(notification.publish(update), "publish the live control request");
        test.step(false);
    };
    request(0);
    if (rotating)
    {
        test.input.imu.delta_angle[0] = .0008f;
        test.input.imu.delta_angle[1] = -.0012f;
        test.input.imu.delta_angle[2] = .0016f;
    }
    test.drain();
    using Group = FormalEskf::session_type::Group;
    auto const & position_report = session.report(Group::gnss_position);
    auto const & velocity_report = session.report(Group::gnss_velocity);
    auto const position_resets = position_report.counts.resets;
    auto const velocity_resets = velocity_report.counts.resets;
    test.gps.eph = position_sigma;
    test.gps.s_variance_m_s = velocity_sigma;
    request(5); // Horizontal position and velocity, no height correction.
    for (unsigned i = 0; i < 1000 && (position_report.counts.resets == position_resets ||
                                      velocity_report.counts.resets == velocity_resets);
         ++i)
    {
        test.step(++test.ticks % 13 == 0);
    }

    double const sigma_p = std::min(10., std::max(.5, double(position_sigma)));
    double const sigma_v = std::max(.3, double(velocity_sigma));
    expect(position_report.counts.resets == position_resets + 1 &&
               velocity_report.counts.resets == velocity_resets + 1 &&
               position_report.reset.epoch.raw_time_us == session.m_gnss.input.sample.stamp.time_us &&
               velocity_report.reset.epoch.raw_time_us == session.m_gnss.input.sample.stamp.time_us &&
               session.m_gnss.input.sample.horizontal_accuracy_m == double(position_sigma) &&
               session.m_gnss.input.sample.speed_accuracy_m_s == double(velocity_sigma),
           "re-enabled controls reset once using the actual selected receiver sigmas");
    if (rotating)
    {
        auto const & state = session.state();
        auto const & q = state.q_nb.coefficients();
        matrix::Dcm<double> const R{matrix::Quaternion<double>{q(0), q(1), q(2), q(3)}};
        matrix::Vector3<double> const offset{.75, .625, -.625};
        matrix::Vector3<double> omega;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            omega(axis) = double(test.input.imu.delta_angle[axis]) / .004 - state.b_g(axis);
        }
        // Independent geometric derivative, without the production cross-product helper.
        double const dt = 1e-6;
        matrix::Dcm<double> const plus{matrix::AxisAngle<double>{omega * dt}};
        matrix::Dcm<double> const minus{matrix::AxisAngle<double>{omega * -dt}};
        matrix::Vector3<double> const expected_velocity = -(R * plus * offset - R * minus * offset) / (2. * dt);
        // Independent WGS-84 formula into the actual working frame. Its origin
        // need not be the antenna: staged attachment can anchor the IMU point.
        long double const latitude = static_cast<long double>(test.gps.latitude_deg) * std::acos(-1.L) / 180.L;
        long double const longitude = static_cast<long double>(test.gps.longitude_deg) * std::acos(-1.L) / 180.L;
        long double const flattening = 1.L / 298.257223563L;
        long double const eccentricity = flattening * (2.L - flattening);
        long double const radius = 6378137.L / std::sqrt(1.L - eccentricity * std::sin(latitude) * std::sin(latitude));
        long double const altitude = test.gps.altitude_ellipsoid_m;
        long double const ecef[] = {(radius + altitude) * std::cos(latitude) * std::cos(longitude),
                                    (radius + altitude) * std::cos(latitude) * std::sin(longitude),
                                    (radius * (1.L - eccentricity) + altitude) * std::sin(latitude)};
        auto const & frame = session.navigation_frame().working();
        matrix::Vector3<double> antenna;
        for (unsigned row = 0; row < 3; ++row)
        {
            long double value = 0;
            for (unsigned column = 0; column < 3; ++column)
            {
                value += frame.m_C_ne(row, column) * (ecef[column] - frame.m_origin_e(column));
            }
            antenna(row) = double(value);
        }
        matrix::Vector3<double> const expected_position = antenna - R * offset;
        expect(expected_velocity.norm() > .1, "nonzero geometry cannot pass through a missing compensation");
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expect(std::abs(state.v_n(axis) - expected_velocity(axis)) < 2e-7,
                   "re-entry velocity reset subtracts the rotating antenna velocity exactly once");
            if (axis < 2)
            {
                expect(std::abs(state.p_n(axis) - expected_position(axis)) < 2e-7,
                       "re-entry position reset projects the antenna into the working frame and subtracts its lever "
                       "arm once");
            }
        }
    }
    auto const & covariance = session.covariance();
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        double const expected = sigma_v * sigma_v * (axis == 2 ? 2.25 : 1.);
        expect(std::abs(covariance(3 + axis, 3 + axis) - expected) < 1e-10,
               "velocity reset squares the floored sigma and applies the Down variance multiplier once");
        if (axis < 2)
        {
            expect(std::abs(covariance(axis, axis) - 2. * sigma_p * sigma_p) < 1e-10,
                   "R-GNSS-RESET assigns the sum of both prepared horizontal variances to each reset axis");
        }
    }
}

void gnss_loss_recovery(GnssLoss kind)
{
    GnssFixture test;
    test.navigate();
    test.land.landed = test.land.at_rest = false;
    test.advance(400);
    test.drain();
    auto & session = test.input.filter.m_session;
    auto const good = test.gps;
    auto const before = session.m_gnss.lifecycle.state();
    auto const quality_pass = session.gnss_state().quality_result.last_pass_us;
    auto const selected = session.gnss_state().input.time_us;
    auto const resets = session.resets();
    if (kind == GnssLoss::quality)
    {
        test.gps.fix_type = 2;
    }
    else if (kind == GnssLoss::innovation)
    {
        test.gps.latitude_deg += .01;
        test.gps.vel_n_m_s = 30.f;
    }

    using Stop = runtime::GnssFusion::StopReason;
    bool stopped = false;
    for (unsigned i = 1; i <= 2000; ++i)
    {
        bool const was_active = session.m_gnss.lifecycle.state().horizontal_position.active;
        test.step(++test.ticks % 13 == 0 && kind != GnssLoss::outage);
        auto const & current = session.m_gnss.lifecycle.state();
        if (was_active && !current.horizontal_position.active)
        {
            stopped = true;
            auto const reason = kind == GnssLoss::quality ? Stop::poor_quality : Stop::data_timeout;
            expect(kind != GnssLoss::innovation && !current.velocity.active &&
                       current.horizontal_position.stop_reason == reason && current.velocity.stop_reason == reason &&
                       session.fusion_time_us() - before.horizontal_position.last_fuse_time_us >= 7000000,
                   "the stop transition identifies quality failure versus publisher timeout after its own deadline");
        }
        if (i == 500 || i == 1500)
        {
            auto const valid = session.output_validity(clock_us);
            expect(valid.dead_reckoning && valid.gps_position == (i == 500) && valid.gps_velocity == (i == 500) &&
                       current.horizontal_position.active && current.velocity.active &&
                       current.horizontal_position.last_fuse_time_us == before.horizontal_position.last_fuse_time_us &&
                       current.velocity.last_fuse_time_us == before.velocity.last_fuse_time_us,
                   "one-second dead reckoning and five-second usability precede the seven-second session timeout");
            expect((session.gnss_state().input.time_us == selected) == (kind == GnssLoss::outage) &&
                       (session.gnss_state().quality_result.last_pass_us > quality_pass) ==
                           (kind == GnssLoss::innovation),
                   "receipt, passing quality and successful fusion are separate clocks");
        }
    }
    auto const & expired = session.m_gnss.lifecycle.state();
    if (kind == GnssLoss::innovation)
    {
        expect(expired.horizontal_position.active && expired.velocity.active &&
                   session.resets().position_count > resets.position_count &&
                   session.resets().velocity_count > resets.velocity_count,
               "fresh quality-accepted data with both groups expired performs the permitted coupled reset");
    }
    else
    {
        expect(stopped && !expired.horizontal_position.active && !expired.velocity.active &&
                   session.resets().position_count == resets.position_count &&
                   session.resets().velocity_count == resets.velocity_count,
               "stopped sources remain inactive while waiting for recovery, without fabricating a reset");
    }

    test.gps = good;
    auto const corrections = session.m_gnss.corrections;
    test.advance(16000);
    auto const valid = session.output_validity(clock_us);
    expect(!valid.dead_reckoning && valid.gps_position && valid.gps_velocity &&
               session.m_gnss.corrections > corrections,
           "returning real observations recover active corrections and usable output through ordinary lifecycle rules");
}
} // namespace formal_eskf::testing
