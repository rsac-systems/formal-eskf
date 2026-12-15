// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <bit>
#include <cmath>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    for (std::size_t r = 0; r < Matrix::row_count; ++r)
    {
        for (std::size_t c = 0; c < Matrix::column_count; ++c)
        {
            if (std::bit_cast<std::uint64_t>(a(r, c)) != std::bit_cast<std::uint64_t>(b(r, c)))
            {
                return false;
            }
        }
    }
    return true;
}

void warm_imu(ImuFixture & test)
{
    for (unsigned i = 0; i < 180; ++i)
    {
        test.step();
    }
    expect(!test.filter.m_session.fault(), "populate and wrap real delayed IMU history");
}

void disable_gravity()
{
    std::int32_t const off = 0;
    expect(param_set_no_notification(param_find("FESKF_GRAV_EN"), &off) == 0,
           "disable gravity before constructing an IMU-policy fixture");
}

void distinctive_prior(FormalEskf::session_type & session)
{
    for (std::size_t row = 0; row < 15; ++row)
    {
        for (std::size_t column = 0; column < 15; ++column)
        {
            // Strictly diagonally dominant symmetric positive covariance.
            session.m_covariance(row, column) = row == column ? .1 + .01 * double(row) : .0001;
        }
    }
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        session.m_state.b_a(axis) = .1 + .01 * double(axis);
        session.m_state.b_g(axis) = .02 + .01 * double(axis);
    }
}
} // namespace

void imu_reset_commit(bool accel, bool gyro)
{
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    distinctive_prior(session);
    auto const state = session.state();
    auto const P = session.covariance();
    auto const old_source = session.imu_history().source();
    auto const old_time = session.fusion_time_us();
    auto const seed = session.m_seed_time_us;
    auto const reset = session.resets();
    test.imu.accel_device_id += accel;
    test.imu.gyro_calibration_count += gyro;
    // A later current-output failure exposes the already committed ingress reset.
    // This is an explicit transaction injection, not ordinary sensor traffic.
    session.m_output.m_current.v_n(0) = NAN;
    test.step();
    expect(session.fault() && session.fusion_time_us() == old_time && session.m_seed_time_us == seed &&
               same_bits(session.state().q_nb.coefficients(), state.q_nb.coefficients()) &&
               same_bits(session.state().p_n, state.p_n) && same_bits(session.state().v_n, state.v_n),
           "late output failure retains the ingress bias reset without advancing the main state or reseeding");
    auto selected = [&](std::size_t row) { return (accel && row >= 9 && row < 12) || (gyro && row >= 12); };
    for (std::size_t row = 0; row < 15; ++row)
    {
        for (std::size_t column = 0; column < 15; ++column)
        {
            double expected = P(row, column);
            if (selected(row) || selected(column))
            {
                expected = row != column ? 0. : row < 12 ? .04 : .01;
            }
            expect(session.covariance()(row, column) == expected,
                   "only selected bias covariance rows/columns reset to the declared startup variances");
        }
    }
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        expect(session.state().b_a(axis) == (accel ? 0. : state.b_a(axis)) &&
                   session.state().b_g(axis) == (gyro ? 0. : state.b_g(axis)),
               "unselected bias group is bit-preserved at the reset boundary");
    }
    auto const & history = session.m_imu_history.m_samples;
    expect(history.get_oldest().sample.source.matches(old_source) &&
               history.get_newest().sample.source.accelerometer_id == test.imu.accel_device_id &&
               history.get_newest().sample.source.gyroscope_calibration == test.imu.gyro_calibration_count &&
               session.imu_source_changes().accelerometer_time_us == (accel ? test.imu.timestamp_sample : 0) &&
               session.imu_source_changes().gyroscope_time_us == (gyro ? test.imu.timestamp_sample : 0),
           "old and replacement provenance coexist; reset events use the actual accepted input epoch");
    expect(session.resets().attitude_count == reset.attitude_count &&
               session.resets().position_count == reset.position_count &&
               session.resets().velocity_count == reset.velocity_count &&
               session.resets().height_count == reset.height_count &&
               session.resets().vertical_velocity_count == reset.vertical_velocity_count &&
               session.resets().odometry_count == reset.odometry_count,
           "bias-only reset never invents a controller reset");
}

void imu_change_failure(ImuFailure failure)
{
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    distinctive_prior(session);
    if (failure == ImuFailure::reset_variance)
    {
        // Corrupt a consumed reset setting after valid construction, not an unchecked P premise.
        session.m_startup.m_parameters.accelerometer_bias_variance = NAN;
    }
    auto const state = session.state();
    auto const P = session.covariance();
    auto const source = session.imu_history().source();
    auto const epoch = session.imu_history().latest_time_us();
    auto const predictions = session.statistics().predictions;
    ++test.imu.accel_device_id;
    std::uint32_t elapsed = formal_eskf::px4::profile::input_period_us;
    switch (failure)
    {
    case ImuFailure::duplicate:
        elapsed = 0;
        break;
    case ImuFailure::nonfinite:
        test.imu.delta_velocity[0] = NAN;
        break;
    case ImuFailure::gyro_clipped:
        test.imu.delta_angle_clipping = 1;
        break;
    case ImuFailure::unknown_clipping:
        test.imu.delta_velocity_clipping = 8;
        break;
    case ImuFailure::oversized_gap:
        elapsed = 50001;
        break;
    case ImuFailure::reset_variance:
        break;
    }
    test.step(elapsed);
    expect(session.fault() && same_bits(session.state().b_a, state.b_a) && same_bits(session.state().b_g, state.b_g) &&
               same_bits(session.state().p_n, state.p_n) && same_bits(session.state().v_n, state.v_n) &&
               same_bits(session.state().q_nb.coefficients(), state.q_nb.coefficients()) &&
               same_bits(session.covariance(), P) && session.imu_history().source().matches(source) &&
               session.imu_history().latest_time_us() == epoch && session.statistics().predictions == predictions &&
               session.imu_source_changes().accelerometer_time_us == 0,
           "bad replacement input or failed numerical reset cannot commit a source handoff or any state/P");
}

void imu_source_history()
{
    disable_gravity();
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    auto const seed = session.m_seed_time_us;
    auto const resets = session.resets();
    test.imu.accel_calibration_count = 255;
    test.step();
    session.m_state.b_a(0) = .13;
    session.m_state.b_g(1) = .03;
    test.imu.accel_calibration_count = 0; // Producer uint8 counter wraps.
    test.step(24000);
    auto const event = test.imu.timestamp_sample;
    expect(!session.fault() && session.state().b_a(0) == 0. && session.state().b_g(1) == .03 &&
               session.imu_source_changes().accelerometer_time_us == event &&
               session.imu_history().latest()->sample.source.accelerometer_calibration == 0,
           "calibration wrap is a real accel-only source event; an admitted hold does not require reseeding");
    session.m_state.b_a(0) = .17; // A distinguishable estimate after the completed reset.
    for (unsigned i = 0; i < 120; ++i)
    {
        test.step();
        expect(!session.fault() && session.state().b_a(0) == .17 && session.state().b_g(1) == .03 &&
                   session.imu_source_changes().accelerometer_time_us == event,
               "retained older calibrations and the later wrapped source cannot reset the new bias again");
    }
    expect(session.m_seed_time_us == seed && session.statistics().gaps == 1 &&
               session.resets().attitude_count == resets.attitude_count &&
               session.resets().odometry_count == resets.odometry_count,
           "source/hold history drains chronologically with one gap and no controller reset");
}

void imu_clipping_health()
{
    disable_gravity();
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    uORB::Publication<vehicle_land_detected_s> publication{ORB_ID(vehicle_land_detected)};
    vehicle_land_detected_s land{};
    land.at_rest = land.landed = true;
    for (unsigned mask = 0; mask < 8; ++mask)
    {
        test.imu.delta_velocity_clipping = static_cast<std::uint8_t>(mask);
        for (unsigned i = 0; i < 70; ++i)
        {
            land.timestamp = test.imu.timestamp_sample + 4000;
            expect(publication.publish(land), "supply fresh actual land context");
            test.step();
        }
        auto const & permission = session.bias_learning_result().bias_update;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expect(permission.accelerometer[axis] == ((mask & (1U << axis)) == 0) && permission.gyroscope[axis],
                   "every known clipping mask inhibits only corresponding accelerometer learning at delayed time");
        }
        expect(!session.fault() && session.vertical_health().state().last_update_time_us == session.fusion_time_us(),
               "accepted clipped increments keep real prediction and health chronology alive");
    }
    test.imu.delta_velocity_clipping = 0;
    for (unsigned i = 0; i < 360; ++i)
    {
        land.timestamp = test.imu.timestamp_sample + 4000;
        expect(publication.publish(land), "maintain fresh rest during clipping recovery");
        test.step();
    }
    auto const & health = session.vertical_health().state();
    expect(!session.fault() && !health.bad_clipping && health.clip_count == std::array<std::uint16_t, 3>{} &&
               session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{true, true, true},
           "clear samples drain real clipping evidence and restore permission rather than latching it");
    for (unsigned i = 0; i < 900; ++i)
    {
        test.step(); // Stop refreshing land; its retained evidence must expire.
    }
    expect(!session.m_imu_context.land.known &&
               session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{false, false, false},
           "expired rest cannot waive the absence of real navigation aiding");
}

void imu_noise_prediction(unsigned clipping, bool prior_fault)
{
    disable_gravity();
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    auto & history = session.m_imu_history.m_samples;
    auto & pending = history[(history.get_oldest_index() + 1) % history.get_length()];
    // Isolate the prediction boundary: fail later observation selection, after
    // the real Run path has evaluated permissions and committed its prediction.
    pending.time_us += 1;
    pending.sample.accelerometer_clipping = static_cast<std::uint8_t>(clipping);
    session.m_vertical_health.m_state.bad_vertical_acceleration = prior_fault;
    auto const configured = session.estimator_parameters();
    auto expected_parameters = configured;
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        double const accel_variance = prior_fault || (clipping & (1U << axis)) ? 4.9 * 4.9 : ESKF_CFG_ACCEL_VARIANCE;
        expected_parameters.process_noise.specific_force_variance(axis) = accel_variance;
        // Strict below / equality / above, on distinguishable body axes.
        double const factor = axis == 0 ? .5 : axis == 1 ? 1. : 2.;
        session.m_covariance(9 + axis, 9 + axis) = factor * accel_variance;
        session.m_covariance(12 + axis, 12 + axis) = factor * ESKF_CFG_GYRO_VARIANCE;
        if (axis != 0)
        {
            expected_parameters.process_noise.accelerometer_bias_random_walk_variance_density(axis) = 0.;
            expected_parameters.process_noise.gyroscope_bias_random_walk_variance_density(axis) = 0.;
        }
    }
    // Remove cross terms so this deliberately selected covariance is plainly PSD.
    for (unsigned row = 0; row < 15; ++row)
    {
        for (unsigned column = 0; column < 15; ++column)
        {
            if (row != column)
            {
                session.m_covariance(row, column) = 0.;
            }
        }
    }
    // At rest with level axes these stored biases produce negative North
    // acceleration and positive yaw rate regardless of learning permissions.
    session.m_state.b_a(0) = .125;
    session.m_state.b_g(2) = -.03125;
    auto expected_state = session.state();
    auto expected_P = session.covariance();
    auto const prior_P = expected_P;
    expect(succeeded(formal_eskf::predict(expected_state, expected_P, pending.sample.mean_rates(),
                                          pending.sample.angular_interval_s(), expected_parameters, expected_state,
                                          expected_P)),
           "independent policy oracle calls the core with explicitly selected variances and intensities");
    auto const prior = session.state();
    auto const fusion = session.fusion_time_us();
    test.step();
    expect(session.fault() && session.fusion_time_us() == fusion + 4000 &&
               session.output_predictor().fusion_time_us() == fusion && same_bits(session.covariance(), expected_P) &&
               same_bits(session.state().v_n, expected_state.v_n),
           "real Run chooses the declared clipping/fault noise before bias thresholds and core prediction");
    auto const & state = session.state();
    expect(same_bits(state.b_a, prior.b_a) && same_bits(state.b_g, prior.b_g) && state.v_n(0) < prior.v_n(0) &&
               state.q_nb.q0() * state.q_nb.q3() > 0. &&
               same_bits(state.q_nb.coefficients(), expected_state.q_nb.coefficients()),
           "prediction keeps and subtracts stored accelerometer and gyro biases");

    for (unsigned axis = 0; axis < 3; ++axis)
    {
        double const accel_increment = axis == 0 ? ESKF_CFG_ACCEL_BIAS_DENSITY * .004 : 0.;
        double const gyro_increment = axis == 0 ? ESKF_CFG_GYRO_BIAS_DENSITY * .004 : 0.;
        expect(std::abs(session.covariance()(9 + axis, 9 + axis) - prior_P(9 + axis, 9 + axis) - accel_increment) <
                       1e-14 &&
                   std::abs(session.covariance()(12 + axis, 12 + axis) - prior_P(12 + axis, 12 + axis) -
                            gyro_increment) < 1e-14,
               "bias intensity contributes dt once below threshold; equality and above add zero");
        expect(session.estimator_parameters().process_noise.specific_force_variance(axis) ==
                   configured.process_noise.specific_force_variance(axis),
               "transient noise selection never mutates configured defaults");
    }
}

void imu_noise_recovery()
{
    disable_gravity();
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    session.m_covariance(9, 9) = 10.; // Above normal variance 1, below clipped variance 24.01.
    unsigned clipped_steps = 0, released_steps = 0, restored_steps = 0;
    for (unsigned i = 0; i < 380; ++i)
    {
        test.imu.delta_velocity_clipping = i < 160 ? vehicle_imu_s::CLIPPING_X : 0;
        auto const & history = session.m_imu_history.m_samples;
        auto const pending = history[(history.get_oldest_index() + 1) % history.get_length()].sample;
        auto const P = session.covariance();
        test.step();
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            double const threshold = (pending.accelerometer_clipping & (1U << axis)) ? 24.01 : ESKF_CFG_ACCEL_VARIANCE;
            double const a = P(9 + axis, 9 + axis) < threshold ? ESKF_CFG_ACCEL_BIAS_DENSITY * .004 : 0.;
            double const g = P(12 + axis, 12 + axis) < ESKF_CFG_GYRO_VARIANCE ? ESKF_CFG_GYRO_BIAS_DENSITY * .004 : 0.;
            expect(std::abs(session.covariance()(9 + axis, 9 + axis) - P(9 + axis, 9 + axis) - a) < 1e-13 &&
                       std::abs(session.covariance()(12 + axis, 12 + axis) - P(12 + axis, 12 + axis) - g) < 1e-13,
                   "ordinary Run reevaluates each noise threshold from that step's prior covariance");
        }
        if (pending.accelerometer_clipping != 0)
        {
            ++clipped_steps;
            released_steps += session.covariance()(9, 9) > P(9, 9);
        }
        else if (clipped_steps != 0)
        {
            restored_steps += session.covariance()(9, 9) == P(9, 9);
        }
        expect(!session.fault(), "noise release/recovery is an ordinary healthy prediction sequence");
    }
    expect(clipped_steps == 160 && released_steps == 160 && restored_steps > 100,
           "clipping releases configured bias intensity; clearing restores the original threshold immediately");
}

void imu_peaks_and_holds()
{
    disable_gravity();
    ImuFixture test;
    warm_imu(test);
    auto & session = test.filter.m_session;
    uORB::Publication<vehicle_land_detected_s> publication{ORB_ID(vehicle_land_detected)};
    vehicle_land_detected_s land{};
    land.at_rest = land.landed = true;
    unsigned holds = 0, inhibited = 0, recovered = 0;
    for (unsigned i = 0; i < 450; ++i)
    {
        // Distinct acceleration/angle periods and decays, within the direct profile.
        test.imu.delta_velocity_dt = 3800;
        test.imu.delta_velocity[2] = i < 20 ? -.114f : float(-9.80665 * .0038);
        test.imu.delta_angle[0] = i < 20 ? .016f : 0.f;
        std::uint32_t const elapsed = i == 35 ? 24000 : 4000;
        land.timestamp = test.imu.timestamp_sample + elapsed;
        expect(publication.publish(land), "publish actual rest evidence before IMU arrival");
        auto const & history = session.m_imu_history.m_samples;
        auto const pending = history[(history.get_oldest_index() + 1) % history.get_length()];
        auto const before = session.bias_learning_result();
        auto const prior = session.state();
        auto const rates = pending.sample.mean_rates();
        double force2 = 0., angular2 = 0.;
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            force2 += std::pow(rates.specific_force_b(axis) - prior.b_a(axis), 2);
            angular2 += std::pow(rates.angular_rate_b(axis) - prior.b_g(axis), 2);
        }
        double const force = std::max(std::sqrt(force2), (1. - pending.sample.acceleration_interval_s() / .5) *
                                                             before.specific_force_peak);
        double const angular =
            std::max(std::sqrt(angular2), (1. - pending.sample.angular_interval_s() / .5) * before.angular_rate_peak);
        test.step(elapsed);
        auto const & after = session.bias_learning_result();
        expect(!session.fault() && std::abs(after.specific_force_peak - force) < 1e-11 &&
                   std::abs(after.angular_rate_peak - angular) < 1e-11 &&
                   after.high_dynamics == (force > 25. || angular > 3.),
               "real delayed intervals use independent force/angle decays; a held gap creates no extra peak samples");
        holds += pending.time_us - pending.start_time_us > pending.sample.angular_period_us + 200;
        if (after.high_dynamics)
        {
            ++inhibited;
            expect(after.bias_update.accelerometer == std::array<bool, 3>{false, false, false} &&
                       after.bias_update.gyroscope == std::array<bool, 3>{true, true, true},
                   "high dynamics inhibits accel learning without disabling gyro learning");
        }
        else if (inhibited != 0 && session.m_imu_context.land.known)
        {
            recovered += after.bias_update.accelerometer == std::array<bool, 3>{true, true, true};
        }
    }
    expect(holds == 1 && inhibited > 20 && recovered > 100,
           "the fixture reaches a held interval, sustained peak inhibition and real recovery");

    // Expiring an already-held fault changes this step's health result, not the
    // permissions/noise that consumed its preceding value.
    auto & health = session.m_vertical_health.m_state;
    health.bad_vertical_acceleration = true;
    health.last_bad_time_us = session.fusion_time_us() + 4000 - 3000000;
    test.step();
    expect(!session.vertical_health().state().bad_vertical_acceleration &&
               session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{false, false, false},
           "current health clearance does not retroactively change preceding-fault learning decisions");
    test.step();
    expect(session.bias_learning_result().bias_update.accelerometer == std::array<bool, 3>{true, true, true},
           "next real step consumes the cleared health verdict");
}
} // namespace formal_eskf::testing
