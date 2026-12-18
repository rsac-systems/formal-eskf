// SPDX-License-Identifier: BSD-3-Clause
#include <algorithm>
#include <numbers>

#include "session_fixture.hpp"

namespace
{
using ins_test::Context;
using Fixture = ins_test::Fixture<>;
constexpr double dt = ins_test_profile::period_us * 1e-6;
constexpr double latitude_deg = 47.397742;
// Local meridian scale near the fixture origin. Only short northbound runs use it.
constexpr double metres_per_degree = 111190.;

bool start_flight(Fixture & f)
{
    if (!f.configured || !f.run(8500) || !f.session.output_validity(f.imu.time_us).gps_velocity)
    {
        return false;
    }
    f.landed = false;
    f.at_rest = false;
    return true;
}

void false_rest(Context & t, std::string_view p)
{
    for (bool rest : {false, true})
    {
        Fixture f;
        t.expect(start_flight(f), p, "qualified stationary start");
        auto & gps = f.input.gnss;
        auto & s = f.session;
        auto const start = f.step;
        // Two seconds of real acceleration, then constant speed through a GNSS outage.
        for (unsigned i = 1; i <= 4000; ++i)
        {
            double const elapsed = i * dt;
            f.imu.delta_velocity_b(0) = i <= 500 ? 1.5 * dt : 0.;
            gps.velocity_n(0) = std::min(3., 1.5 * elapsed);
            double const distance = i <= 500 ? .75 * elapsed * elapsed : 3. * (elapsed - 1.);
            gps.latitude_deg = latitude_deg + distance / metres_per_degree;
            f.send_gnss = i <= 1500;
            t.expect(f.tick(), p, "straight motion and loss of GNSS");
        }
        auto const before = s.diagnostics(f.imu.time_us);
        t.expect(std::abs(s.state().v_n(0) - 3.) < .2 && !before.gnss.velocity.active, p,
                 "the vehicle is moving after expiry of genuine velocity support");
        f.landed = true;
        f.at_rest = rest;
        t.expect(f.run(500), p, "same landing report with or without false rest");
        auto const during = s.diagnostics(f.imu.time_us);
        t.expect(s.bias_learning_result().bias_update.accelerometer[0] == rest, p,
                 "rest also changes horizontal bias permissions during loss of aiding");
        bool const updated = during.zero_velocity.successes > before.zero_velocity.successes;
        t.expect(updated == (rest && ESKF_ZUPT) && !during.gnss.velocity.active, p,
                 "only reported rest with ZUPT enabled can impose zero without refreshing GNSS");
        t.expect(updated ? std::abs(s.state().v_n(0)) < 1. : std::abs(s.state().v_n(0) - 3.) < .2, p,
                 "detect the wrong velocity against constant-speed truth");
        f.landed = false;
        f.at_rest = false;
        t.expect(f.run(100), p, "clear the delayed rest context");
        auto const cleared = s.diagnostics(f.imu.time_us).zero_velocity.successes;
        t.expect(f.run(250) && s.diagnostics(f.imu.time_us).zero_velocity.successes == cleared, p,
                 "leaving rest stops further zero updates after the delayed horizon");
        f.send_gnss = true;
        for (unsigned i = 1; i <= 5000; ++i)
        {
            gps.latitude_deg = latitude_deg + 3. * ((f.step + 1 - start) * dt - 1.) / metres_per_degree;
            t.expect(f.tick(), p, "resume the genuine stream");
        }
        t.expect(s.output_validity(f.imu.time_us).gps_velocity && std::abs(s.state().v_n(0) - 3.) < .2, p,
                 "real velocity aiding recovers the moving solution");

        // Isolate the gravity admission path with an out-of-band force.
        Fixture vertical;
        vertical.send_gnss = false;
        vertical.at_rest = rest;
        t.expect(vertical.run(1000), p, "tilt seed without position aiding");
        vertical.imu.delta_velocity_b(2) *= 1.3;
        t.expect(vertical.run(250) && vertical.session.gravity().active == rest, p,
                 "rest independently bypasses the magnitude band even with ZUPT disabled");
    }
}

using Group = ins_test::Session::Group;

auto counts(Fixture const & f, Group group)
{
    return f.session.diagnostics(f.imu.time_us).groups[static_cast<std::size_t>(group)].counts;
}

void gnss_drift(Context & t, std::string_view p)
{
    enum class Error
    {
        none,
        step,
        gradual
    };
    for (auto const error : {Error::none, Error::step, Error::gradual})
    {
        Fixture f;
        t.expect(start_flight(f) && f.run(250), p, "qualified hover before the fault");
        // Drain prior samples at both ends so the counts cover the injected inputs only.
        f.send_gnss = false;
        t.expect(f.run(55), p, "drain healthy observations");
        f.send_gnss = true;
        auto const position = counts(f, Group::gnss_position);
        auto const velocity = counts(f, Group::gnss_velocity);
        // The IMU stays level and stationary. Only the receiver moves.
        constexpr double omega = std::numbers::pi / 30.;
        for (unsigned i = 0; i < 7500; ++i)
        {
            auto const phase = omega * i * dt;
            double const offset = error == Error::gradual ? 3. * (1. - std::cos(phase))
                                  : error == Error::step  ? 6.
                                                          : 0.;
            f.input.gnss.latitude_deg = latitude_deg + offset / metres_per_degree;
            f.input.gnss.velocity_n(0) = error == Error::gradual ? 3. * omega * std::sin(phase) : 0.;
            t.expect(f.tick(), p, "apply the receiver trace");
        }
        f.send_gnss = false;
        t.expect(f.run(55), p, "consume the last injected pair");
        auto const after = counts(f, Group::gnss_position);
        if (error == Error::step)
        {
            t.expect(after.rejected > position.rejected, p, "a discontinuous six-metre step triggers the gate");
            continue;
        }
        auto const speed = counts(f, Group::gnss_velocity);
        auto const valid = f.session.output_validity(f.imu.time_us);
        t.expect(valid.gps_position && valid.gps_velocity && after.corrected == position.corrected + 300 &&
                     speed.corrected == velocity.corrected + 300 && after.rejected == position.rejected &&
                     speed.rejected == velocity.rejected,
                 p, "all thirty seconds pass both gates");
        double const north = f.session.body_output().position_n(0);
        t.expect(error == Error::none ? std::abs(north) < .1 : north > 5. && north < 7., p,
                 "the gradual shared fault can yield available position far from hover truth");
    }
}

double heading(Fixture const & f)
{
    auto const q = f.session.body_output().q_nb.coefficients();
    return std::atan2(2. * (q(0) * q(3) + q(1) * q(2)), 1. - 2. * (q(2) * q(2) + q(3) * q(3)));
}

void magnetic_rotation(Context & t, std::string_view p)
{
    for (bool rotated : {false, true})
    {
        Fixture f;
        t.expect(start_flight(f) && f.run(250), p, "establish the undisturbed heading in hover");
        auto & field = f.input.magnetic.field_gauss;
        auto const original = field;
        auto const & s = f.session;
        t.expect(std::abs(heading(f)) < .01 && s.output_validity(f.imu.time_us).magnetic, p,
                 "true north before disturbance");

        // Wait out the previous samples. Count only evaluations at the affected horizon.
        for (unsigned i = 0; i < 5500; ++i)
        {
            double const angle = (std::numbers::pi / 6.) * std::min(1., i * dt / 20.);
            field = rotated ? ins_test::Vector::from_row_major({.2 * std::cos(angle), .2 * std::sin(angle), .4})
                            : original * 2.;
            t.expect(f.tick(), p, "apply magnetic disturbance");
        }
        auto const before = counts(f, Group::magnetic);
        t.expect(f.run(500), p, "hold the disturbed field through another 100 observations");
        auto const after = counts(f, Group::magnetic);
        if (rotated)
        {
            auto const & monitor = s.magnetic_state().heading.state();
            t.expect(after.corrected == before.corrected + 100 && s.output_validity(f.imu.time_us).magnetic &&
                         monitor.consistent && !monitor.observable && std::abs(heading(f)) > .35,
                     p, "usable and consistent in hover can still be wrong by over twenty degrees");
        }
        else
        {
            t.expect(after.corrected == before.corrected && !s.output_validity(f.imu.time_us).magnetic, p,
                     "persistent double strength withdraws magnetic heading");
        }
    }
}

double tilt_degrees(Fixture const & f)
{
    auto const q = f.session.body_output().q_nb.coefficients();
    // Angle between the true and estimated Down directions. The rig stays level.
    return 2. * std::asin(std::hypot(q(1), q(2))) * 180. / std::numbers::pi;
}

void gravity_gate(Context & t, std::string_view p)
{
    for (bool diagonal : {false, true})
    {
        Fixture f;
        t.expect(start_flight(f), p, "level hover");
        f.send_gnss = false;
        t.expect(f.run(3000), p, "gravity available after loss of GNSS");
        auto const start = counts(f, Group::gravity);
        // Differentiate a sin^4 displacement, then difference exact velocities.
        constexpr double omega = std::numbers::pi / 16.;
        double previous = 0.;
        double peak = 0.;
        for (unsigned i = 1; i <= 4000; ++i)
        {
            double const phase = i * dt * omega;
            double const speed = 6. / omega * std::pow(std::sin(phase), 3) * std::cos(phase);
            double const change = speed - previous;
            f.imu.delta_velocity_b(0) = diagonal ? change / std::numbers::sqrt2 : 0.;
            f.imu.delta_velocity_b(1) = diagonal ? change / std::numbers::sqrt2 : change;
            previous = speed;
            t.expect(f.tick(), p, "apply lateral force without rotation");
            peak = std::max(peak, tilt_degrees(f));
        }
        auto const end = counts(f, Group::gravity);
        // The stationary warmup constrains the prior differently when ZUPT is compiled out.
        constexpr double axial_limit = ESKF_ZUPT ? .8 : 1.;
        constexpr double diagonal_limit = ESKF_ZUPT ? 1.3 : 1.7;
        t.expect(end.rejected > start.rejected && end.corrected > start.corrected &&
                     peak < (diagonal ? diagonal_limit : axial_limit),
                 p, "gate large residuals and retain small ones in both directions");
        f.imu.delta_velocity_b(0) = f.imu.delta_velocity_b(1) = 0.;
        t.expect(f.run(1000) && tilt_degrees(f) < 1. && counts(f, Group::gravity).corrected > end.corrected, p,
                 "gravity updates resume after acceleration ends");
    }

    Fixture f;
    t.expect(start_flight(f), p, "known level prior");
    f.send_magnetic = false;
    f.imu.delta_angle_b(0) = dt * std::numbers::pi / 18.;
    t.expect(f.run(250) && tilt_degrees(f) > 8., p, "one second of erroneous gyro motion creates tilt error");
    f.imu.delta_angle_b(0) = 0.;
    f.send_gnss = false;
    auto const before = counts(f, Group::gravity);
    t.expect(f.run(8000), p, "level accelerometer without magnetic or GNSS aiding");
    auto const after = counts(f, Group::gravity);
    t.expect(after.rejected == before.rejected && after.corrected > before.corrected, p,
             "the gate does not suppress correction of a real tilt error");
    double const tilt = tilt_degrees(f);
    if constexpr (ESKF_ZUPT)
    {
        t.expect(tilt < 1., p, "the default warmup permits sub-degree recovery in 32 seconds");
    }
    else
    {
        // Retain the adverse response observed with and without gating. Reassess if it changes.
        t.expect(tilt > 1. && tilt < 2., p, "without ZUPT the same maneuver misses sub-degree recovery");
        t.expect(f.run(7000) && tilt_degrees(f) > 3., p, "continued tilt drift is observable at 60 seconds");
    }
}
} // namespace

int main(int argc, char ** argv)
{
    formal_eskf::test::configure_backend_test();
    formal_eskf::test::Case const cases[]{
        {"TC-R-FAULT-01", "binary64", false_rest},
        {"TC-R-FAULT-02", "binary64", gnss_drift},
        {"TC-R-FAULT-03", "binary64", magnetic_rotation},
        {"TC-R-FAULT-04", "binary64", gravity_gate},
    };
    return formal_eskf::test::run_cases(cases, argc, argv);
}
