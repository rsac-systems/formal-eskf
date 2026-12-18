// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <array>
#include <deque>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
sensor_gps_s gps_sample(std::uint64_t sample_time)
{
    sensor_gps_s sample{};
    sample.timestamp_sample = sample_time;
    sample.timestamp = sample_time + 100;
    sample.device_id = 201;
    sample.latitude_deg = 47.397742;
    sample.longitude_deg = 8.545594;
    sample.altitude_msl_m = 488.;
    sample.altitude_ellipsoid_m = 535.;
    sample.vel_ned_valid = true;
    sample.fix_type = 3;
    sample.satellites_used = 12;
    sample.hdop = sample.vdop = .7f;
    sample.eph = .7f;
    sample.epv = 1.f;
    sample.s_variance_m_s = .2f;
    return sample;
}

void warm_history(ImuFixture & test)
{
    for (unsigned i = 0; i < 180; ++i)
    {
        test.step();
    }
    expect(!test.filter.m_session.fault() && test.filter.m_session.statistics().predictions == 127,
           "warm and wrap actual history before testing a timing event");
}
} // namespace

void timing_history()
{
    ImuFixture test;
    auto & session = test.filter.m_session;
    auto const seed = test.imu.timestamp_sample;
    expect(session.imu_history().configuration().imu_length == 54, "250 Hz profile derives 54 retained intervals");
    for (unsigned step = 1; step <= 220; ++step)
    {
        test.step();
        auto const predictions = step < 54 ? 0 : step - 53;
        auto const fusion = seed + std::uint64_t(predictions) * 4000;
        expect(!session.fault() && session.fusion_time_us() == fusion &&
                   session.statistics().predictions == predictions &&
                   session.output_predictor().current().time_us == seed + std::uint64_t(step) * 4000 &&
                   session.imu_history().entries() == std::min(step, 54U),
               "independent integer ledger matches seed/fill and more than three physical wraps");
        if (step >= 54)
        {
            expect(session.output_predictor().fusion_time_us() == fusion &&
                       session.imu_history().fusion_time_us() == fusion,
                   "feedback and history acknowledgment refer to the committed delayed endpoint");
        }
        test.filter.Run();
        expect(session.statistics().predictions == predictions && session.fusion_time_us() == fusion,
               "a timer callback without new input cannot predict or acknowledge again");
    }
}

void timing_offsets()
{
    std::int32_t const delay_ms = 7;
    expect(param_set_no_notification(param_find("FESKF_GPS_DLY"), &delay_ms) == 0, "set residual GPS delay at startup");
    ImuFixture test;
    for (unsigned i = 0; i < 10; ++i)
    {
        test.step();
    }
    uORB::Publication<sensor_gps_s> publication{ORB_ID(vehicle_gps_position)};
    auto const gps = gps_sample(test.imu.timestamp_sample + 4000);
    expect(publication.publish(gps), "publish before its admitting IMU callback");
    test.step();
    auto & session = test.filter.m_session;
    auto const expected = gps.timestamp_sample - 7000 - 2000;
    expect(session.m_observations.entries()[0] == 1 && session.m_observations.m_gnss.get_newest().time_us == expected,
           "admission subtracts only residual delay and half the initial mean period");

    test.imu.delta_angle_dt = test.imu.delta_velocity_dt = 4200;
    test.imu.delta_velocity[2] = float(-9.80665 * .0042);
    bool selected = false;
    for (unsigned i = 0; i < 70; ++i)
    {
        test.step(4200);
        expect(!session.fault(), "changing admitted period remains in the declared timing envelope");
        if (session.gnss_state().input.sample.stamp.time_us == gps.timestamp_sample)
        {
            selected = true;
            expect(session.gnss_state().input.time_us == expected &&
                       session.gnss_state().input.half_period_us == 2000 &&
                       session.gnss_state().input.residual_delay_us == 7000,
                   "selection retains the frozen epoch even as the later mean period changes");
        }
    }
    expect(selected && session.m_admissions[0].selected == 1 && session.m_observations.half_period_us() > 2000,
           "the mean really changed, without retiming or selecting the old event twice");
}

void timing_gnss_schedule()
{
    ImuFixture test;
    auto & session = test.filter.m_session;
    auto const seed = test.imu.timestamp_sample;
    uORB::Publication<sensor_gps_s> publication{ORB_ID(vehicle_gps_position)};
    uORB::Publication<vehicle_land_detected_s> land_publication{ORB_ID(vehicle_land_detected)};
    vehicle_land_detected_s land{};
    std::deque<std::uint64_t> pending;
    constexpr std::array<std::uint64_t, 4> jitter{0, 3000, 7000, 25000};
    unsigned sent = 0, consumed = 0;
    std::uint64_t last_selected = 0;
    for (unsigned step = 1; step <= 400; ++step)
    {
        auto const arrival = seed + std::uint64_t(step) * 4000 + 700;
        auto const sample_time = seed + 10000 + std::uint64_t(sent) * 50000;
        if (sent < 24 && sample_time + jitter[sent % jitter.size()] <= arrival)
        {
            expect(publication.publish(gps_sample(sample_time)), "publish independently scheduled 20 Hz GNSS");
            pending.push_back(sample_time);
            ++sent;
        }
        if (step == 1 || step == 150)
        {
            land.timestamp = seed + std::uint64_t(step) * 4000;
            land.landed = land.at_rest = step == 1;
            expect(land_publication.publish(land), "publish a known-at rest/takeoff transition");
        }
        test.step();
        auto const fusion = seed + std::uint64_t(step < 54 ? 0 : step - 53) * 4000;
        if (!pending.empty() && pending.front() - 2000 <= fusion)
        {
            last_selected = pending.front();
            pending.pop_front();
            ++consumed;
        }
        expect(!session.fault() && session.fusion_time_us() == fusion && session.m_admissions[0].accepted == sent &&
                   session.m_admissions[0].selected == consumed &&
                   session.m_observations.entries()[0] == pending.size(),
               "integer schedule ledger accounts for every admitted, pending and selected 20 Hz event");
        if (consumed != 0)
        {
            expect(session.gnss_state().input.sample.stamp.time_us == last_selected &&
                       session.gnss_state().input.time_us == last_selected - 2000,
                   "all GNSS consumers retain one selected event rather than the newest wall-time message");
            auto const & context = session.gnss_state().context;
            expect(context.land.known && context.land.at_rest == (last_selected - 2000 < seed + 600000),
                   "a later takeoff message cannot retrospectively change selected GNSS rest permission");
        }
    }
    expect(sent == 24 && consumed == 24 && pending.empty(), "ordinary slower GNSS is not discarded at each IMU tick");
    using Admission = FormalEskf::observation_history_type::Admission;
    for (auto stamp : {last_selected, last_selected - 1})
    {
        expect(publication.publish(gps_sample(stamp)), "publish a duplicate/regression after the queue is empty");
        test.filter.Run();
        expect(session.m_admissions[0].result.decision == Admission::out_of_order &&
                   session.m_admissions[0].accepted == 24 && session.m_admissions[0].selected == 24 &&
                   session.m_observations.entries()[0] == 0,
               "empty queue retains the source watermark and cannot replay old evidence");
    }
}

void timing_burst(bool capacity_fault)
{
    ImuFixture test;
    warm_history(test);
    auto & session = test.filter.m_session;
    if (capacity_fault)
    {
        // Explicit storage-fault partition, not a supported deployment length.
        expect(session.m_observations.m_magnetic.allocate(2), "inject a two-slot observation storage limit");
    }
    auto const before = test.imu.timestamp_sample;
    auto const predictions = session.statistics().predictions;
    auto const contexts = session.m_observations.m_context.get_newest().time_us;
    uORB::Publication<vehicle_magnetometer_s> publication{ORB_ID(vehicle_magnetometer)};
    vehicle_magnetometer_s mag{};
    mag.device_id = 301;
    mag.magnetometer_ga[0] = .2f;
    mag.magnetometer_ga[2] = .4f;
    for (unsigned n = 1; n <= 5; ++n)
    {
        clock_us = before + std::uint64_t(n) * 10000 + 700;
        mag.timestamp_sample = before + std::uint64_t(n) * 10000;
        mag.timestamp = clock_us;
        expect(publication.publish(mag), "publish several sensor events while no new IMU interval is available");
        test.filter.Run();
        expect(session.statistics().predictions == predictions && session.m_admissions[1].selected == 0 &&
                   session.m_observations.m_context.get_newest().time_us == contexts,
               "aiding callbacks queue future events without invented IMU/context or fusion work");
    }
    expect(session.m_admissions[1].accepted == 5 && session.m_admissions[1].overflow == (capacity_fault ? 3U : 0U),
           "normal storage retains the burst; constrained storage reports each actual overwritten record");
    test.step(50000);
    expect(!session.fault() && session.imu_history().latest()->start_time_us == before &&
               session.imu_history().latest()->time_us == before + 50000 &&
               session.imu_history().latest()->sample.angular_period_us == 4000,
           "the maximum permitted real input gap is represented as one held/measured interval");
    for (unsigned n = 0; n < 53; ++n)
    {
        test.step();
    }
    auto const & input = session.magnetic_state().input;
    expect(!session.fault() && session.fusion_time_us() == before + 50000 &&
               input.sample.stamp.time_us == before + 50000 && session.m_admissions[1].selected == 1 &&
               session.m_admissions[1].superseded == (capacity_fault ? 1U : 4U) && session.m_admissions[1].expired == 0,
           "the delayed gap selects only the newest eligible event and distinguishes supersession from overflow");
    expect(!session.m_zero_velocity_imu_valid && session.gravity().sampler.m_interval_us == 4000 &&
               session.imu_context().time_us == before + 50000,
           "held 46 ms creates no zero-velocity permission or gravity samples; only the real 4 ms is accumulated");
}

void timing_transport()
{
    ImuFixture test;
    warm_history(test);
    auto & session = test.filter.m_session;
    auto const before = session.statistics().predictions;
    auto const losses = test.filter.m_generation_loss;
    auto const endpoint = test.imu.timestamp_sample;
    // vehicle_imu's pinned queue has one slot: four publications at
    // one timestamp lose three records without creating an IMU time gap.
    for (unsigned n = 0; n < 4; ++n)
    {
        test.imu.timestamp_sample = endpoint + 4000;
        test.imu.timestamp = test.imu.timestamp_sample + 500;
        test.imu.accel_device_id = 51 + n;
        expect(test.publication.publish(test.imu), "publish multiple generations before one callback");
    }
    clock_us = endpoint + 4700;
    test.filter.Run();
    expect(!session.fault() && test.filter.m_generation_loss == losses + 3 &&
               session.statistics().predictions == before + 1 && session.statistics().gaps == 0 &&
               session.imu_history().source().accelerometer_id == 54,
           "one Run consumes the newest transport generation once, without inventing timestamp gaps");
    test.filter.Run();
    expect(session.statistics().predictions == before + 1 && test.filter.m_generation_loss == losses + 3,
           "timer dispatch does not redrain or recount the consumed uORB generation");
}

void timing_retained_age(std::uint64_t age_us)
{
    ImuFixture test;
    warm_history(test);
    auto & session = test.filter.m_session;
    uORB::Publication<vehicle_magnetometer_s> publication{ORB_ID(vehicle_magnetometer)};
    vehicle_magnetometer_s mag{};
    mag.device_id = 301;
    mag.timestamp = mag.timestamp_sample = test.imu.timestamp_sample + 4000;
    mag.magnetometer_ga[0] = .2f;
    mag.magnetometer_ga[2] = .4f;
    expect(publication.publish(mag), "admit a real magnetic event before the retained-age fault");
    test.step();
    expect(session.m_observations.entries()[1] == 1, "the event is actually pending");
    if (session.m_observations.entries()[1] == 0)
    {
        return;
    }
    // Controlled retained-epoch fault. Normal profile delay/storage bounds keep
    // admitted events future to fusion; this does not claim ordinary traffic can
    // produce a 100 ms overdue record. Verify the real caller's expiry accounting.
    auto & queue = session.m_observations.m_magnetic;
    queue[queue.get_oldest_index()].time_us = session.fusion_time_us() + 4000 - age_us;
    test.step();
    bool const expired = age_us >= 100000;
    auto const & report = session.m_admissions[1];
    expect(!session.fault() && report.selected == unsigned(!expired) && report.expired == unsigned(expired) &&
               report.superseded == 0 && report.overflow == 0 && session.m_observations.entries()[1] == 0,
           "expiry equality is strict and cannot be counted as selection, supersession or transport loss");
    test.step();
    expect(report.selected == unsigned(!expired) && report.expired == unsigned(expired),
           "a removed old record cannot be selected or expired again");
}

void timing_fault(TimingFault kind)
{
    ImuFixture test;
    warm_history(test);
    auto & session = test.filter.m_session;
    auto const fusion = session.fusion_time_us();
    auto const current = session.output_predictor().current().time_us;
    if (kind == TimingFault::output_expiry)
    {
        for (auto age : {99999U, 100000U, 100001U})
        {
            clock_us = current + age;
            test.filter.Run();
            expect(session.output_validity(clock_us).healthy == (age < 100000) && session.fusion_time_us() == fusion &&
                       session.output_predictor().current().time_us == current,
                   "backup expiry uses wall time at the exact age boundary without advancing prediction");
        }
        return;
    }
    if (kind == TimingFault::oversized_gap)
    {
        test.step(50001);
    }
    else
    {
        // Corrupt the pending history's endpoint while retaining occupancy.
        auto & history = session.m_imu_history.m_samples;
        history[(history.get_oldest_index() + 1) % history.get_length()].time_us += 1;
        test.step();
    }
    expect(session.fault() && session.imu_history().fusion_time_us() == fusion &&
               session.output_predictor().fusion_time_us() == fusion && !session.output_validity(clock_us).healthy,
           "unsupported gap/history mismatch cannot acknowledge or feed back a completed step");
    auto const committed = kind == TimingFault::oversized_gap ? fusion : fusion + 4000;
    expect(session.fusion_time_us() == committed,
           "late selection failure retains the preceding prediction commit; rejected raw input does not predict");
    auto const operation = kind == TimingFault::oversized_gap ? runtime::InsOperation::input
                                                              : runtime::InsOperation::observation_selection;
    auto const predictions = session.statistics().predictions;
    expect(session.m_failure_operation == operation && session.statistics().errors == 1,
           "history/admission failure reports its actual first failed phase");
    for (unsigned tick = 0; tick < 20; ++tick)
    {
        test.step();
        expect(session.fault() && session.m_failure_operation == operation && session.statistics().errors == 1 &&
                   session.fusion_time_us() == committed && session.statistics().predictions == predictions &&
                   session.output_predictor().fusion_time_us() == fusion,
               "later good input neither repairs missing history implicitly nor acknowledges failed work");
    }
}
} // namespace formal_eskf::testing
