// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <string_view>

#include <formal_eskf/linalg/backend/px4_matrix.hpp>
#include <formal_eskf/runtime/session/ins_session.hpp>
#include "DeploymentProfile.hpp"

namespace
{
namespace profile = formal_eskf::px4::profile;
using Backend = formal_eskf::linalg::Px4MatrixBackend<double>;
using Session = formal_eskf::runtime::InsSession<Backend, profile::InsLayout>;
using Vector = Session::vector3_type;

static_assert(ESKF_CODEGEN && !ESKF_QUAT_APPROX && !ESKF_RESET_APPROX);
static_assert(ESKF_MAG_TILT && ESKF_ZUPT && !ESKF_CFG_IMU_ACCUMULATION && profile::input_period_us == 4000);

struct Sample
{
    std::uint64_t time_us{};
    bool resting{};
    Vector delta_velocity_b;
    Vector delta_angle_b;
    bool magnetic{};
    Vector field_b;
    bool gnss{};
    double latitude_deg{}, longitude_deg{}, altitude_m{};
    Vector velocity_n;
};

bool read_vector(Vector & value)
{
    double x{}, y{}, z{};
    if (!(std::cin >> x >> y >> z))
    {
        return false;
    }
    value = Vector::from_row_major({x, y, z});
    return true;
}

bool read_sample(Sample & sample)
{
    return (std::cin >> sample.time_us >> sample.resting) && read_vector(sample.delta_velocity_b) &&
           read_vector(sample.delta_angle_b) && (std::cin >> sample.magnetic) && read_vector(sample.field_b) &&
           (std::cin >> sample.gnss >> sample.latitude_deg >> sample.longitude_deg >> sample.altitude_m) &&
           read_vector(sample.velocity_n);
}

void receive_gnss(Session & session, Sample const & sample)
{
    Session::observation_history_type::GnssSample gps{};
    gps.stamp = {sample.time_us, {201, 0, profile::gnss::selected_stream_id}};
    gps.latitude_deg = sample.latitude_deg;
    gps.longitude_deg = sample.longitude_deg;
    gps.altitude_ellipsoid_m = sample.altitude_m;
    gps.altitude_msl_m = sample.altitude_m;
    gps.velocity_n = sample.velocity_n;
    gps.velocity_valid = true;
    gps.horizontal_accuracy_m = 0.7;
    gps.vertical_accuracy_m = 1.0;
    gps.speed_accuracy_m_s = 0.2;
    gps.hdop = 0.7;
    gps.vdop = 0.9;
    gps.fix_type = 3;
    gps.satellites = 12;
    session.receive_gnss(gps, sample.time_us);
}

// Side records carry the delayed IMU-point state in the working frame, before any output projection.
void snapshot(Session const & session, Session::Diagnostics const & d)
{
    auto const & working = session.navigation_frame().working();
    Vector origin_e;
    Session::matrix3_type axes;
    bool const located = succeeded(working.ned_to_ecef({}, origin_e)) && succeeded(working.rotation_from_ecef(axes));

    std::cout << "# " << session.fusion_time_us() << ' ' << d.completed_fusion_us << ' ' << d.covariance_time_us << ' '
              << d.output_time_us << ' ' << d.session_id << ' ' << d.frame_epoch << ' ' << located;

    auto const write = [](auto const & matrix)
    {
        for (std::size_t row = 0; row < matrix.row_count; ++row)
        {
            for (std::size_t col = 0; col < matrix.column_count; ++col)
            {
                std::cout << ' ' << matrix(row, col);
            }
        }
    };
    write(origin_e);
    write(axes);

    auto const & state = session.state();
    write(state.p_n);
    write(state.v_n);
    auto const & q = state.q_nb;
    std::cout << ' ' << q.q0() << ' ' << q.q1() << ' ' << q.q2() << ' ' << q.q3();
    write(state.b_a);
    write(state.b_g);
    write(session.covariance());
    std::cout << '\n';
}

enum class Trace
{
    navigation,
    snapshots,
    innovations,
    gravity
};

// The counters are independent of event selection. A skipped or duplicated
// diagnostic must be detectable even if it was a rejected measurement.
void report_gate(char const * name, formal_eskf::runtime::FusionDiagnostic const & group, std::uint64_t fusion)
{
    auto const & epoch = group.epoch;
    if (epoch.evaluation_time_us != fusion || fusion == 0)
    {
        return;
    }

    using Outcome = formal_eskf::runtime::FusionDiagnostic::Outcome;
    auto const outcome = group.outcome == Outcome::corrected  ? "corrected"
                         : group.outcome == Outcome::rejected ? "rejected"
                         : group.outcome == Outcome::checked  ? "checked"
                                                              : "failed";
    std::cout << "gate " << name << ' ' << epoch.session_id << ' ' << epoch.frame_epoch << ' ' << epoch.device_id << ' '
              << epoch.source_generation << ' ' << epoch.raw_time_us << ' ' << fusion << ' ' << epoch.order << ' '
              << outcome << ' ' << group.gate_valid;
    if (group.gate_valid)
    {
        for (std::size_t i = 0; i < group.dimension; ++i)
        {
            std::cout << ' ' << group.innovation[i] << ' ' << group.variance[i] << ' ' << group.test_ratio[i];
        }
    }
    std::cout << '\n';
}

void report(Session const & session, Session::BodyOutput const & body, std::uint64_t now, Trace trace)
{
    auto const & p = body.geographic;
    auto const & v = body.velocity_n;
    auto const & q = body.q_nb;
    auto const c = session.capabilities(now);
    auto const d = session.diagnostics(now);
    auto const & position = d.groups[static_cast<std::size_t>(Session::Group::gnss_position)];
    auto const & velocity = d.groups[static_cast<std::size_t>(Session::Group::gnss_velocity)];
    auto const & magnetic = d.groups[static_cast<std::size_t>(Session::Group::magnetic)];
    auto const & input = d.inputs[0];

    auto const fusion = session.fusion_time_us();
    if (trace == Trace::innovations)
    {
        auto const & height = d.groups[static_cast<std::size_t>(Session::Group::gnss_height)];
        report_gate("position", position, fusion);
        report_gate("velocity", velocity, fusion);
        report_gate("height", height, fusion);
        report_gate("magnetic", magnetic, fusion);

        std::cout << "tick " << now << ' ' << fusion << ' ' << d.output_time_us << ' ' << d.completed_fusion_us << ' '
                  << d.covariance_time_us << ' ' << d.session_id << ' ' << d.frame_epoch;
        for (auto const * group : {&position, &velocity, &height, &magnetic})
        {
            auto const & counts = group->counts;
            std::cout << ' ' << counts.evaluations << ' ' << counts.corrected << ' ' << counts.rejected << ' '
                      << counts.failed;
        }
        std::cout << '\n';
        return;
    }

    bool const reset = position.last_reset_us == fusion || velocity.last_reset_us == fusion;
    if ((trace == Trace::snapshots && fusion % 1000000U == 0) || (trace == Trace::gravity && reset))
    {
        snapshot(session, d);
    }

    std::cout << body.epoch.sample_time_us << ' ' << session.fusion_time_us() << ' ' << body.geographic_available << ' '
              << p.latitude_deg << ' ' << p.longitude_deg << ' ' << p.height_ellipsoid_m << ' ' << v(0) << ' ' << v(1)
              << ' ' << v(2) << ' ' << q.q0() << ' ' << q.q1() << ' ' << q.q2() << ' ' << q.q3() << ' '
              << c.attitude.available << ' ' << c.heading.available << ' ' << c.horizontal_position.available << ' '
              << c.vertical_position.available << ' ' << c.horizontal_velocity.available << ' '
              << c.vertical_velocity.available << ' ' << c.global_position.available << ' ' << input.accepted << ' '
              << input.rejected << ' ' << input.selected << ' ' << magnetic.counts.corrected;

    for (auto const * group : {&position, &velocity})
    {
        auto const & counts = group->counts;
        std::cout << ' ' << counts.corrected << ' ' << counts.rejected << ' ' << counts.resets << ' ' << counts.failed
                  << ' ' << group->epoch.raw_time_us << ' ' << group->reset.epoch.raw_time_us << ' '
                  << counts.reset_failures;
    }
    if (trace == Trace::gravity)
    {
        auto const & gravity = d.groups[static_cast<std::size_t>(Session::Group::gravity)];
        std::cout << ' ' << d.gravity_enabled << ' ' << gravity.counts.corrected;
    }
    std::cout << '\n';
}

bool step(Session & session, Sample const & sample, Trace trace)
{
    Session::ImuInput imu{};
    imu.source.accelerometer_id = 101;
    imu.source.gyroscope_id = 102;
    imu.angular_period_us = imu.acceleration_period_us = profile::input_period_us;
    imu.time_us = sample.time_us;
    imu.delta_velocity_b = sample.delta_velocity_b;
    imu.delta_angle_b = sample.delta_angle_b;
    bool const rest = sample.resting;
    Session::ContextInput context{{sample.time_us, true, rest, rest, false}, {sample.time_us, true, !rest, false}};

    bool const active = session.initialized();
    session.process_imu(imu, sample.time_us, context);
    session.take_innovations();
    if (session.fault())
    {
        return false;
    }
    if (!active)
    {
        return true;
    }

    if (sample.gnss)
    {
        receive_gnss(session, sample);
    }
    if (sample.magnetic)
    {
        session.receive_magnetic({{sample.time_us, {301, 0}}, sample.field_b}, sample.time_us);
    }
    if (!session.fusion_ready())
    {
        return true;
    }

    session.begin_fusion();
    std::optional<Session::magnetic_model_type::sample_type> model;
    if (session.model_request().required)
    {
        model = Session::magnetic_model_type::sample_type{0., std::atan2(40., 20.), std::hypot(20., 40.)};
    }
    if (!session.complete_fusion(model))
    {
        return false;
    }

    session.take_innovations();
    Session::BodyOutput body;
    if (!session.prepare_output(body))
    {
        return false;
    }
    session.update_bias_stability();
    report(session, body, sample.time_us, trace);
    return !session.fault() && !session.statistics().errors;
}
} // namespace

int main(int argc, char ** argv)
{
    Trace trace = Trace::navigation;
    bool const no_gravity = argc > 1 && std::string_view(argv[1]) == "--no-gravity-aiding";
    int const next = no_gravity ? 2 : 1;
    if (argc == 2 && std::string_view(argv[1]) == "--snapshots")
    {
        trace = Trace::snapshots;
    }
    else if (argc == 2 && std::string_view(argv[1]) == "--innovations")
    {
        trace = Trace::innovations;
    }
    else if (argc == next + 1 && std::string_view(argv[next]) == "--gravity-diagnostics")
    {
        trace = Trace::gravity;
    }
    else if (argc != next)
    {
        return 1;
    }

    Session session(profile::session_parameters<Session>(1));
    if (!session.configure_timing(profile::history::parameters) ||
        !session.configure_gravity(profile::gravity::enabled && !no_gravity) ||
        !session.configure_magnetic({true, true, 0}) || !session.configure_sensor_positions({}))
    {
        std::cerr << "Invalid navigation configuration\n";
        return 1;
    }

    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    if (trace == Trace::innovations)
    {
        std::cout << "gate-trace-v1\n";
    }
    else
    {
        std::cout
            << "time fusion geographic lat lon height vn ve vd q0 q1 q2 q3 tilt heading hp vp hv vv global "
               "accepted rejected selected magnetic p_corrected p_rejected p_resets p_failed p_sample p_reset_sample "
               "p_reset_failures v_corrected v_rejected v_resets v_failed v_sample v_reset_sample v_reset_failures";
        if (trace == Trace::gravity)
        {
            std::cout << " gravity_enabled gravity_corrected";
        }
        std::cout << '\n';
    }

    Sample sample{};
    std::uint64_t previous{};
    while (std::cin >> std::ws && !std::cin.eof())
    {
        if (!read_sample(sample) || (previous && sample.time_us - previous != profile::input_period_us) ||
            !step(session, sample, trace))
        {
            std::cerr << "Invalid input or INS failure at " << sample.time_us << '\n';
            return 1;
        }
        previous = sample.time_us;
    }
    return previous && std::cin.eof() && std::cout ? 0 : 1;
}
