// SPDX-License-Identifier: BSD-3-Clause
#include "accumulation_fixture.hpp"

#include <vector>

namespace
{
using namespace ins_test;

void clipping_availability(Context & test, std::string_view profile)
{
    Fixture f;
    f.send_gnss = f.send_magnetic = f.send_barometer = false;
    f.at_rest = false;
    f.imu.accelerometer_clipping_available = false;
    test.expect(f.tick() && f.session.initialized(), profile,
                "ordinary IMU startup does not require optional clipping metadata");
    test.expect(f.run(100), profile, "unknown metadata permits real prediction and gravity refinement");
    auto view = f.session.diagnostics(f.imu.time_us);
    test.expect(view.predictions > 0 && !view.gravity_clipping_available && f.session.gravity().corrections > 0 &&
                    f.session.vertical_health().state().last_update_time_us == 0,
                profile, "gravity uses admissible IMU values without inventing a clipping-health verdict");

    f.imu.accelerometer_clipping_available = true;
    auto const before_known = f.session.gravity().corrections;
    test.expect(f.run(20), profile, "known latest metadata has not reached the delayed horizon");
    view = f.session.diagnostics(f.imu.time_us);
    test.expect(!view.gravity_clipping_available && f.session.gravity().corrections > before_known, profile,
                "delayed inputs retain unavailable metadata while refinement continues");
    test.expect(f.run(100), profile, "known-clear data reaches delayed fusion");
    view = f.session.diagnostics(f.imu.time_us);
    test.expect(view.gravity_clipping_available && f.session.vertical_health().state().last_update_time_us != 0,
                profile, "known metadata resumes clipping-dependent health evaluation");

    f.imu.accelerometer_clipping = 1;
    test.expect(f.run(100), profile, "known clipped intervals can still propagate");
    auto const stopped = f.session.gravity().corrections;
    test.expect(f.run(100) && f.session.gravity().corrections == stopped, profile,
                "reported clipping blocks gravity correction even with acceptable force magnitude");
    f.imu.accelerometer_clipping = 0;
    f.imu.accelerometer_clipping_available = false;
    test.expect(f.run(100), profile, "absence of metadata does not inherit the old clipping report");
    test.expect(f.session.vertical_health().state().last_update_time_us == 0 &&
                    !f.session.diagnostics(f.imu.time_us).gravity_clipping_available &&
                    f.session.gravity().corrections > stopped,
                profile, "withdraw clipping-dependent health but retain actual gravity refinement");

    Fixture clipped;
    clipped.imu.accelerometer_clipping = 1;
    test.expect(clipped.tick() && !clipped.session.initialized(), profile,
                "known clipping still blocks ordinary startup");
    clipped.imu.accelerometer_clipping = 0;
    clipped.imu.accelerometer_clipping_available = false;
    test.expect(clipped.tick() && clipped.session.initialized(), profile,
                "later usable IMU values permit startup without manufactured clipping metadata");

    Fixture invalid;
    invalid.imu.accelerometer_clipping_available = false;
    invalid.imu.delta_velocity_b(0) = std::numeric_limits<double>::quiet_NaN();
    test.expect(invalid.tick() && !invalid.session.initialized(), profile,
                "missing metadata does not bypass finite-value validation");

    Session::InitialAttitude prior{{}, {0.0001, 0.0001, 0.0001}};
    Fixture external;
    external.imu.time_us = 1000000;
    external.imu.accelerometer_clipping_available = false;
    test.expect(external.session.initialize_attitude(prior, external.imu, 1000000, {}), profile,
                "explicit attitude prior also admits unavailable supplemental metadata");

    Fixture inconsistent;
    inconsistent.imu.time_us = 1000000;
    inconsistent.imu.accelerometer_clipping_available = false;
    inconsistent.imu.accelerometer_clipping = 1;
    test.expect(!inconsistent.session.initialize_attitude(prior, inconsistent.imu, 1000000, {}) &&
                    !inconsistent.session.fault() && !inconsistent.session.initialized(),
                profile, "unknown metadata must use the explicit zero fallback, not contradictory clipping bits");
}

template <typename Runtime> void observation_clipping(Context & test, std::string_view profile, Fixture<Runtime> & f)
{
    using Outcome = formal_eskf::runtime::FusionDiagnostic::Outcome;

    struct Input
    {
        std::uint64_t time_us{};
        std::uint32_t period_us{};
        formal_eskf::runtime::ImuSource source{};
        std::uint8_t clipping{};
        bool available{};
    };

    std::vector<Input> inputs;
    f.send_gnss = f.send_magnetic = f.send_barometer = false;
    f.at_rest = false;
    test.expect(f.configured, profile, "clipping fixture configuration accepted");
    std::uint64_t last_order = 0, corrections = 0;
    unsigned unknown_last = 0, known_last = 0, unknown_only = 0, mixed_clipped = 0, clear = 0;
    std::uint8_t clipped_axes = 0;
    for (unsigned i = 0; i < 640; ++i)
    {
        // Clear, unknown, mixed-clear, each clipped axis mixed with unknown, then recovery.
        f.imu.accelerometer_clipping_available = i < 80 || i >= 480 || (i >= 160 && i % 2 == 0);
        f.imu.accelerometer_clipping = 0;
        if (i >= 240 && i < 480 && f.imu.accelerometer_clipping_available)
        {
            f.imu.accelerometer_clipping = static_cast<std::uint8_t>(1U << ((i - 240) / 80));
        }

        // Each discontinuity is followed by clear inputs to expose stale partial metadata.
        for (auto const boundary : {280U, 360U, 440U})
        {
            if (i >= boundary && i < boundary + 8)
            {
                f.imu.accelerometer_clipping_available = true;
                f.imu.accelerometer_clipping = 0;
            }
        }
        if (i == 280)
        {
            ++f.step; // A missing real interval must not enter the gravity observation.
        }
        if (i == 360)
        {
            ++f.imu.source.accelerometer_calibration;
        }
        if (i == 440)
        {
            ++f.imu.source.gyroscope_id;
        }
        inputs.push_back({1000000 + 4000 * std::uint64_t{f.step}, f.imu.acceleration_period_us, f.imu.source,
                          f.imu.accelerometer_clipping, f.imu.accelerometer_clipping_available});
        if (!f.tick())
        {
            test.expect(false, profile, "metadata changes, gap and source changes remain usable for prediction");
            return;
        }
        auto const view = f.session.diagnostics(f.imu.time_us);
        auto const & report = view.groups[static_cast<std::size_t>(Runtime::Group::gravity)];
        if (report.epoch.order == last_order || report.epoch.interval_us == 0)
        {
            continue;
        }
        last_order = report.epoch.order;
        auto const end = report.epoch.raw_time_us;
        auto const start = end - report.epoch.interval_us;
        std::uint64_t duration = 0, previous_end = start;
        bool complete = true, any_known = false, last_available = false;
        std::uint8_t mask = 0;
        formal_eskf::runtime::ImuSource source{};
        for (auto const & input : inputs)
        {
            if (input.time_us <= start || input.time_us > end)
            {
                continue;
            }
            test.expect(input.time_us - input.period_us == previous_end, profile,
                        "gravity observation contains contiguous real input intervals only");
            test.expect(duration == 0 || source.matches(input.source), profile,
                        "gravity observation does not straddle a source or calibration change");
            previous_end = input.time_us;
            source = input.source;
            duration += input.period_us;
            complete &= input.available;
            any_known |= input.available;
            mask |= input.clipping;
            last_available = input.available;
        }
        test.expect(duration == report.epoch.interval_us && previous_end == end, profile,
                    "reported observation duration matches the independent raw-input ledger");
        test.expect(view.gravity_clipping_available == complete, profile,
                    "clipping availability describes every constituent, not the final input");
        auto const expected = mask == 0 ? Outcome::corrected : Outcome::inhibited;
        test.expect(report.outcome == expected && f.session.gravity().corrections == corrections + (mask == 0), profile,
                    "any known clipped axis vetoes the whole observation; unknown alone does not");
        corrections = f.session.gravity().corrections;
        unknown_last += !complete && any_known && !last_available;
        known_last += !complete && any_known && last_available;
        unknown_only += !any_known;
        mixed_clipped += !complete && mask != 0;
        clear += complete && mask == 0;
        clipped_axes |= mask;
    }
    test.expect(unknown_last > 0 && known_last > 0 && unknown_only > 0 && mixed_clipped > 0 && clear > 0 &&
                    clipped_axes == 7,
                profile, "exercise unknown-only, both mixed orders, every clipped axis and clear recovery");
}

void direct_observation_clipping(Context & test, std::string_view profile)
{
    Fixture f;
    observation_clipping(test, profile, f);
}

template <typename Scalar> void accumulated_observation_clipping(Context & test, std::string_view profile)
{
    Fixture<accumulation_test::Session<Scalar>> f{accumulation_test::parameters<Scalar>(), accumulation_test::timing};
    if constexpr (ESKF_QUAT_APPROX)
    {
        test.expect(!f.configured, profile, "unsupported approximate aggregate profile remains rejected");
        return;
    }
    observation_clipping(test, profile, f);
}
} // namespace

int main(int argc, char ** argv)
{
    formal_eskf::test::configure_backend_test();
    formal_eskf::test::Case const cases[]{
        {"TC-R-SENSOR-INPUT-21", "binary64", clipping_availability},
        {"TC-R-SENSOR-INPUT-22", "binary64", direct_observation_clipping},
        {"TC-R-SENSOR-INPUT-23", "binary32", accumulated_observation_clipping<float>},
        {"TC-R-SENSOR-INPUT-23", "binary64", accumulated_observation_clipping<double>}};
    return formal_eskf::test::run_cases(cases, argc, argv);
}
