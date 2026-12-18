// SPDX-License-Identifier: BSD-3-Clause
#include "session_fixture.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace formal_eskf::testing
{
class InsSessionTest
{
    using Session = ins_test::Session;
    using Fixture = ins_test::Fixture<>;
    using Vector = ins_test::Vector;
    using Context = test::Context;

    static constexpr double dt = 0.004;
    static constexpr unsigned lag_ticks = 53;

    static double adjacent(double value, int side)
    {
        if (side == 0)
        {
            return value;
        }
        auto const inf = std::numeric_limits<double>::infinity();
        return std::nextafter(value, side < 0 ? -inf : inf);
    }

    static void equatorial_limits(Context & t, std::string_view p)
    {
        Session s(ins_test_profile::parameters<Session>());
        constexpr std::uint64_t stamp = 100;
        t.expect(succeeded(s.m_navigation_frame.initialize({0, 0, 0})) && s.update_height_datum(stamp, {0, 0, 0}, 0), p,
                 "coincident equatorial frame and datum");

        // At zero latitude and longitude, local East is exactly ECEF Y.
        auto const east = [](double distance) { return Vector::from_row_major({0, distance, 0}); };
        for (int side : {-1, 0, 1})
        {
            auto const at_trigger = s.frame_admission(east(adjacent(1000, side)), {}, stamp);
            t.expect(at_trigger.request == (side >= 0) && at_trigger.datum_usable == (side <= 0), p,
                     "the 1 km trigger and held datum both include equality");
            t.expect(s.frame_admission(east(adjacent(2000, side)), {}, stamp).within_frame == (side <= 0), p,
                     "horizontal working displacement admits 2 km");
            t.expect(s.frame_admission({}, east(adjacent(100, side)), stamp).within_domain == (side <= 0), p,
                     "speed admits 100 m/s");

            // Move ECEF X by one representable step. A step in local Down
            // alone would disappear when added to the Earth radius.
            constexpr double radius = 6378137;
            for (double height : {-1000., 10000.})
            {
                auto const down = radius - adjacent(radius + height, side);
                auto const point = Vector::from_row_major({0, 0, down});
                t.expect(s.frame_admission(point, {}, stamp).within_domain == (height < 0 ? side >= 0 : side <= 0), p,
                         "ellipsoid height includes both endpoints");
            }
        }
        for (auto age : {29999999U, 30000000U, 30000001U})
        {
            t.expect(s.frame_admission({}, {}, stamp + age).datum_usable == (age <= 30000000U), p,
                     "held datum expires after 30 seconds");
        }
        t.expect(!s.frame_admission({}, {}, stamp - 1).datum_usable, p, "a future datum has no support");
    }

    static void meridian_convergence(Context & t, std::string_view p)
    {
        for (double latitude : {-85., 85.})
        {
            Session s(ins_test_profile::parameters<Session>());
            t.expect(succeeded(s.m_navigation_frame.initialize({latitude, 0, 0})), p, "latitude boundary origin");
            auto const measured = std::abs(s.frame_admission({}, {}, 1).frame.point.latitude_deg);
            t.expect(std::abs(measured - 85) < 1e-12, p, "recover the absolute latitude at the geographic limit");
            for (int side : {-1, 0, 1})
            {
                s.m_settings.origin.maximum_latitude_deg = adjacent(measured, side);
                t.expect(s.frame_admission({}, {}, 1).within_domain == (side >= 0), p,
                         "latitude limit includes the represented endpoint in each hemisphere");
            }
        }

        Session s(ins_test_profile::parameters<Session>());
        t.expect(succeeded(s.m_navigation_frame.initialize({84, 0, 0})), p, "high-latitude origin");
        auto const east = [&s](double m) { return s.frame_admission(Vector::from_row_major({0, m, 0}), {}, 1); };
        t.expect(!east(570).request && east(600).request && east(1150).within_frame && !east(1200).within_frame, p,
                 "meridian convergence reaches both angle thresholds before the distance thresholds");

        // Keep the geometry fixed to isolate the two inclusive comparisons.
        auto const angle = Session::frame_angle(east(600).frame.rotation);
        auto & policy = s.m_settings.origin;
        auto const limits = policy;
        for (int side : {-1, 0, 1})
        {
            policy.trigger_angle_rad = adjacent(angle, side);
            t.expect(east(600).request == (side <= 0), p, "rotation trigger includes equality");
            policy = limits;
            policy.maximum_angle_rad = adjacent(angle, side);
            t.expect(east(600).within_frame == (side >= 0), p, "maximum rotation includes equality");
            policy = limits;
        }
    }

    static void equatorial_imu(Fixture & f, double radius, double midpoint_speed, double acceleration)
    {
        f.imu.delta_angle_b(0) = midpoint_speed * dt / radius;
        f.imu.delta_velocity_b(1) = acceleration * dt;
        f.imu.delta_velocity_b(2) = (midpoint_speed * midpoint_speed / radius - ins_test_profile::gravity) * dt;
    }

    static void equatorial_travel(Context & t, std::string_view p)
    {
        Fixture f;
        auto & gps = f.input.gnss;
        gps.latitude_deg = 0;
        gps.longitude_deg = 179.99;
        if (!f.run(8000) || !f.session.body_output().geographic_available)
        {
            t.expect(false, p, "equatorial attachment before travel");
            return;
        }

        auto const & s = f.session;
        auto const initial = s.body_output();
        auto const resets = s.resets().odometry_count;
        auto epoch = initial.epoch.frame_epoch;
        unsigned changes = 0;
        f.at_rest = false;

        // East along the equator at constant ellipsoid height. The local
        // axes turn about North. The centre of curvature lies along Down.
        double const radius = 6378137 + gps.altitude_ellipsoid_m;
        for (unsigned i = 1; i <= 12500; ++i)
        {
            double const time = i * dt;
            double const speed = std::min(10 * time, 50.);
            double const acceleration = i <= 1250 ? 10 : 0;
            double const distance = time <= 5 ? 5 * time * time : 50 * (time - 2.5);
            double const angle = distance / radius;
            double const midpoint = speed - acceleration * dt / 2;
            gps.longitude_deg = std::remainder(179.99 + angle * 180 / std::numbers::pi, 360.);
            gps.velocity_n(1) = speed;
            equatorial_imu(f, radius, midpoint, acceleration);

            if (!f.tick())
            {
                t.expect(false, p, "continuous motion through rebase");
                return;
            }

            auto const body = s.body_output();
            auto const variance = s.navigation_variances();
            auto const & current = body.epoch;
            auto const & delayed = variance.epoch;
            t.expect(current.sample_time_us == f.imu.time_us && delayed.sample_time_us == f.imu.time_us - 212000 &&
                         delayed.frame_epoch == current.frame_epoch &&
                         current.reference_time_us == initial.epoch.reference_time_us &&
                         delayed.reference_time_us == current.reference_time_us,
                     p, "fixed reference with independent current and delayed sample epochs");
            t.expect(body.geographic_available && body.msl_available &&
                         s.capabilities(f.imu.time_us).global_position.available &&
                         std::abs(body.position_n(1) - 6371000 * angle) <= 0.1 &&
                         std::abs(body.velocity_n(1) - speed) <= 0.04 && s.resets().odometry_count == resets,
                     p, "continuous consumer position and velocity across working frames and the dateline");

            if (current.frame_epoch != epoch)
            {
                ++changes;
                t.expect(current.frame_epoch == epoch + 1 && linalg::max_abs(s.state().p_n) < 1e-6 &&
                             std::abs(s.output_predictor().current().p_n(1) - 50 * 0.212) <= 0.1,
                         p, "delayed origin moved, predictor retains the distance flown during the lag");
                epoch = current.frame_epoch;
            }
        }
        t.expect(changes == 2 && s.body_output().geographic.longitude_deg < 0, p,
                 "two automatic kilometer rebases and one dateline crossing");

        // Coast another 20 s without GNSS. The last fix preceded cutoff by 96 ms.
        // Current and delayed distances from that fix are 1004.8 m and 994.2 m.
        auto const fix_time = gps.stamp.time_us;
        t.expect(s.capabilities(f.imu.time_us).msl_altitude.available, p, "MSL available before GNSS loss");
        f.send_gnss = false;
        t.expect(f.run(5000), p, "coast with barometer through GNSS loss");

        auto const cap = s.capabilities(f.imu.time_us);
        t.expect(cap.output_time_us - fix_time == 20096000 && s.fusion_time_us() - fix_time == 19884000, p,
                 "only the current estimate has crossed the 1 km datum limit");
        t.expect(cap.attitude.available && cap.vertical_position.available && cap.vertical_position.aided &&
                     !cap.msl_altitude.available && !cap.msl_altitude.aided &&
                     cap.msl_altitude.reasons == runtime::InsCapabilities::unreferenced,
                 p, "withdraw only MSL support when the current output leaves the held datum");

        f.send_gnss = true;
        double const coast_angle = 50 * (20 + dt) / radius;
        gps.longitude_deg = std::remainder(gps.longitude_deg + coast_angle * 180 / std::numbers::pi, 360.);
        t.expect(f.tick() && !s.capabilities(f.imu.time_us).msl_altitude.available, p,
                 "receiving a pending fix does not restore the datum");

        auto const recovery_time = gps.stamp.time_us;
        f.send_gnss = false;
        t.expect(f.run(lag_ticks) && s.fusion_time_us() == recovery_time &&
                     s.capabilities(f.imu.time_us).msl_altitude.available,
                 p, "the paired fix restores MSL when the delayed estimator reaches it");

        datum_return(f, t, p, radius);
    }

    static void datum_return(Fixture & f, Context & t, std::string_view p, double radius)
    {
        constexpr unsigned braking_ticks = 2000;
        constexpr unsigned return_ticks = 25;
        constexpr unsigned coast_ticks = 5000;
        constexpr unsigned lifetime_ticks = 7500;

        auto const & s = f.session;
        auto const fix_time = s.fusion_time_us();
        t.expect(f.run(coast_ticks - lag_ticks), p, "second coast reaches the held datum boundary");

        // Reverse East velocity from +50 to -50 m/s over 8 s. Net travel is zero.
        // Another 100 ms west puts current East at 995 m and delayed East at 1005.5 m.
        for (unsigned i = 0; i < braking_ticks + return_ticks; ++i)
        {
            double const speed = i < braking_ticks ? 50 - 12.5 * (i + 0.5) * dt : -50;
            equatorial_imu(f, radius, speed, i < braking_ticks ? -12.5 : 0);

            if (!f.tick())
            {
                t.expect(false, p, "return across the datum boundary");
                return;
            }
        }

        auto const returning = s.capabilities(f.imu.time_us);
        t.expect(returning.output_time_us - fix_time == 28100000 && s.fusion_time_us() - fix_time == 27888000, p,
                 "current estimate has returned while delayed estimate remains outside");
        t.expect(returning.attitude.available && returning.vertical_position.available &&
                     returning.vertical_position.aided && !returning.msl_altitude.available &&
                     !returning.msl_altitude.aided &&
                     returning.msl_altitude.reasons == runtime::InsCapabilities::unreferenced,
                 p, "delayed position alone can still withhold MSL");

        t.expect(f.run(lag_ticks) && s.capabilities(f.imu.time_us).msl_altitude.available, p,
                 "both estimates return inside the range before the held datum expires");

        constexpr unsigned elapsed_ticks = coast_ticks + braking_ticks + return_ticks + lag_ticks;
        t.expect(f.run(lifetime_ticks - elapsed_ticks) && f.imu.time_us - fix_time == 30000000 &&
                     s.capabilities(f.imu.time_us).msl_altitude.available,
                 p, "datum age limit is inclusive at the current output epoch");

        t.expect(f.tick(), p, "step beyond the datum lifetime");
        auto const expired = s.capabilities(f.imu.time_us);
        t.expect(expired.vertical_position.available && expired.vertical_position.aided &&
                     !expired.msl_altitude.available && !expired.msl_altitude.aided &&
                     expired.msl_altitude.reasons == runtime::InsCapabilities::unreferenced,
                 p, "current age expiry withdraws MSL before the delayed clock reaches the limit");
    }

public:
    static void identity(Context & t, std::string_view p)
    {
        equatorial_limits(t, p);
        meridian_convergence(t, p);
        equatorial_travel(t, p);

        auto parameters = ins_test_profile::parameters<Session>();
        parameters.session_id = 71;
        Fixture f{parameters};
        auto const unseeded = f.session.navigation_variances();
        t.expect(std::isnan(unseeded.position(0)) && std::isnan(unseeded.velocity(2)) &&
                     std::isnan(unseeded.attitude(1)) && unseeded.epoch.sample_time_us == 0,
                 p, "unavailable covariance is not a zero-uncertainty claim");
        t.expect(f.run(8500), p, "real startup, attachment and delayed feedback");
        auto & s = f.session;
        auto const before = s.state();
        auto const P = s.covariance();
        auto const body = s.body_output();
        auto const variance = s.navigation_variances();
        t.expect(body.epoch.session_id == 71 && body.epoch.seed_time_us != 0 &&
                     body.epoch.sample_time_us == s.output_predictor().current().time_us &&
                     variance.epoch.sample_time_us == s.fusion_time_us() &&
                     variance.epoch.sample_time_us < body.epoch.sample_time_us &&
                     variance.epoch.session_id == body.epoch.session_id &&
                     variance.epoch.frame_epoch == body.epoch.frame_epoch &&
                     body.epoch.reference_time_us == s.navigation_origin().time_us &&
                     body.binding == Session::BodyOutput::Binding::geographic_projection,
                 p, "current body and delayed IMU covariance have explicit context and distinct epochs");
        t.expect(ins_test::same_bits(before.p_n, s.state().p_n) && ins_test::same_bits(P, s.covariance()), p,
                 "reading output does not fuse or mutate covariance");

        // Analytic local point transport: 90-degree yaw and unit body yaw rate.
        Fixture local{parameters};
        local.send_gnss = local.send_barometer = local.send_magnetic = false;
        t.expect(local.run(1500), p, "unattached attitude service");
        auto & l = local.session;
        l.m_sensor_positions.imu_b = Vector::from_row_major({1, 0, 0});
        Session::quaternion_type yaw;
        t.expect(succeeded(Session::quaternion_type::from_coefficients(std::sqrt(.5), 0, 0, std::sqrt(.5), 1e-6, yaw)),
                 p, "analytic unit quaternion");
        auto const shifted = l.body_output(Vector::from_row_major({4, 5, 6}), Vector::from_row_major({1, 2, 3}), yaw,
                                           Vector::from_row_major({0, 0, 1}));
        t.expect(linalg::max_abs(shifted.position_n - Vector::from_row_major({4, 4, 6})) < 1e-12 &&
                     linalg::max_abs(shifted.velocity_n - Vector::from_row_major({2, 2, 3})) < 1e-12,
                 p, "body offset and rotation-induced velocity have the correct signs");
        t.expect(local.session.body_output().binding == Session::BodyOutput::Binding::local_cartesian &&
                     !shifted.geographic_available && !shifted.msl_available,
                 p, "local axes are not labeled geographic North or MSL");
    }

    static void resets(Context & t, std::string_view p)
    {
        Fixture f;
        f.send_gnss = f.send_magnetic = f.send_barometer = false;
        t.expect(f.run(1500), p, "local fixture");
        auto & s = f.session;
        s.m_resets.position_count = s.m_resets.attitude_count = s.m_resets.odometry_count = 255;
        auto const before = s.body_output();
        auto const a = Vector::from_row_major({1, 2, 0}), b = Vector::from_row_major({-3, 4, 0});
        t.expect(s.reset_output({}, {}, a, {.horizontal_position = true}) &&
                     s.reset_output({}, {}, b, {.horizontal_position = true}),
                 p, "two actual resets at one delayed epoch");
        auto const after = s.body_output();
        t.expect(linalg::max_abs(after.position_n - before.position_n - a - b) < 1e-12 &&
                     s.resets().position_count == 1 && s.resets().position_delta(0) == -2 &&
                     s.resets().position_delta(1) == 6 && s.resets().odometry_count == 1,
                 p, "ordered additive deltas survive wrap and match actual current output");
        auto const report = s.resets();
        (void)s.body_output();
        (void)s.output_validity(f.imu.time_us);
        t.expect(s.resets().position_count == report.position_count &&
                     ins_test::same_bits(s.resets().position_delta, report.position_delta),
                 p, "repeated views retain, never reapply or consume resets");

        Session::quaternion_type x, y;
        t.expect(
            succeeded(Session::quaternion_type::from_coefficients(std::sqrt(.5), std::sqrt(.5), 0, 0, 1e-6, x)) &&
                succeeded(Session::quaternion_type::from_coefficients(std::sqrt(.5), 0, std::sqrt(.5), 0, 1e-6, y)),
            p, "noncommuting quarter turns");
        t.expect(s.reset_output(x, {}, {}, {.attitude = true}) && s.reset_output(y, {}, {}, {.attitude = true}), p,
                 "ordered rotations update predictor and report");
        auto const expected = Session::quaternion_type::vector4_type::from_row_major({.5, .5, .5, -.5});
        t.expect(linalg::max_abs(s.resets().attitude_delta.coefficients() - expected) < 1e-12 &&
                     s.resets().attitude_count == 1,
                 p, "same-epoch attitude delta is y*x, including counter rollover");
    }

    static void uncertainty(Context & t, std::string_view p)
    {
        Fixture f;
        f.send_gnss = f.send_barometer = f.send_magnetic = false;
        t.expect(f.run(1500), p, "delayed covariance fixture");
        auto & s = f.session;
        s.m_covariance = Session::covariance_type::identity();
        s.m_covariance(6, 6) = .04;
        s.m_covariance(7, 7) = .09;
        s.m_covariance(8, 8) = .16;
        s.m_covariance(6, 7) = s.m_covariance(7, 6) = .01;
        // Rotate delayed attitude 45 degrees about Down; keep current predictor different.
        auto const angle = std::numbers::pi / 8.;
        t.expect(succeeded(Session::quaternion_type::from_coefficients(std::cos(angle), 0, 0, std::sin(angle), 1e-6,
                                                                       s.m_state.q_nb)),
                 p, "delayed attitude");
        auto const v = s.navigation_variances();
        t.expect(std::abs(v.attitude(0) - .055) < 1e-12 && std::abs(v.attitude(1) - .075) < 1e-12 &&
                     std::abs(v.attitude(2) - .16) < 1e-12,
                 p, "full correlated delayed body covariance rotates into navigation axes");
        auto const current = s.body_output();
        s.m_covariance_time_us -= 1; // A prior covariance epoch must not silently become a nominal epoch.
        t.expect(s.navigation_variances().epoch.sample_time_us + 1 == v.epoch.sample_time_us &&
                     s.capabilities(f.imu.time_us).covariance_time_us == s.m_covariance_time_us &&
                     current.epoch.sample_time_us == s.body_output().epoch.sample_time_us,
                 p, "portable uncertainty provenance comes from covariance owner, not current output");
    }

    static void availability(Context & t, std::string_view p)
    {
        auto parameters = ins_test_profile::parameters<Session>();
        parameters.session_id = 81;
        Fixture f{parameters};
        f.send_gnss = f.send_barometer = f.send_magnetic = false;
        // Allow the same gravity-only convergence window as the direct-rate fixture.
        constexpr auto startup = ESKF_ZUPT ? 1500U : 60'000'000U / ins_test_profile::period_us;
        t.expect(f.run(startup), p, "tilt-only operation");
        auto & s = f.session;
        auto const cap = s.capabilities(f.imu.time_us);
        t.expect(cap.attitude.available && !cap.heading.available && !cap.global_position.available, p,
                 "attitude output does not require global positioning");
        auto const body = s.body_output();
        s.m_fault = true;
        auto const failed = s.capabilities(f.imu.time_us + 4000);
        t.expect(!failed.attitude.available && !s.output_healthy(f.imu.time_us + 4000) &&
                     s.body_output().epoch.sample_time_us == body.epoch.sample_time_us,
                 p, "fault withdraws availability without giving retained data a fresh sample epoch");
        parameters.session_id = 82;
        Fixture restarted{parameters};
        restarted.send_gnss = restarted.send_barometer = restarted.send_magnetic = false;
        t.expect(restarted.run(1500) && restarted.session.body_output().epoch.session_id != body.epoch.session_id, p,
                 "caller-assigned session identity distinguishes restart without claiming continuity");
    }
};
} // namespace formal_eskf::testing

int main(int argc, char ** argv)
{
    formal_eskf::test::configure_backend_test();
    using Test = formal_eskf::testing::InsSessionTest;
    formal_eskf::test::Case const cases[]{{"TC-R-NAV-OUTPUT-01", "session", Test::identity},
                                          {"TC-R-NAV-OUTPUT-02", "session", Test::resets},
                                          {"TC-R-NAV-OUTPUT-03", "session", Test::uncertainty},
                                          {"TC-R-NAV-OUTPUT-04", "session", Test::availability}};
    return formal_eskf::test::run_cases(cases, argc, argv);
}
