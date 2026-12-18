// SPDX-License-Identifier: BSD-3-Clause
#include <algorithm>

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
} // namespace

int main(int argc, char ** argv)
{
    formal_eskf::test::configure_backend_test();
    formal_eskf::test::Case const cases[]{
        {"TC-R-FAULT-01", "binary64", false_rest},
    };
    return formal_eskf::test::run_cases(cases, argc, argv);
}
