// SPDX-License-Identifier: BSD-3-Clause
// Native controls for source-bound caller harnesses. The real PX4/replay
// executables supply independent composition checks; this qualifies witnesses.
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <limits>
#include <initializer_list>
#include FORMAL_ESKF_CALLER_HARNESS

unsigned witness{}, integers{};
std::uint64_t random_state{};
std::uint64_t times{};

void __ESBMC_assert(bool condition, char const * description)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", description);
        std::abort();
    }
}

void __ESBMC_assume(bool condition)
{
    if (!condition)
    {
        std::exit(77);
    }
}

bool nondet_bool()
{
    if (witness == 0 || witness == 1023)
    {
        return witness != 0;
    }
    random_state ^= random_state << 13;
    random_state ^= random_state >> 7;
    random_state ^= random_state << 17;
    return (random_state & 1U) != 0;
}

unsigned nondet_unsigned() { return ++integers; }

std::int32_t nondet_int32() { return std::int32_t((witness >> 8) & 1U); }

std::uint64_t nondet_time() { return ++times; }

float nondet_float() { return float(++integers) * .125F; }

double nondet_double() { return double(++integers) * .25; }

int main(int argc, char ** argv)
{
    witness = argc > 1 ? unsigned(std::strtoul(argv[1], nullptr, 10)) : 0;
    random_state = 0x9e3779b97f4a7c15ULL ^ witness;
#if defined(CALLER_OPTIONAL)
    verify_caller_optional();
#elif defined(CALLER_PROTOCOL)
    verify_module_protocol();
#elif defined(CALLER_STARTUP)
    verify_module_startup_current();
#elif defined(CALLER_REFRESH)
    verify_module_gnss_refresh();
#elif defined(CALLER_RECEIPT)
    verify_module_receipt();
#elif defined(CALLER_PROVIDER)
    verify_module_provider({25., witness & 1U ? 181. : 121., 26., 120.});
    verify_caller_model_optional({-0., NAN, 45.}, witness & 1U);
#elif defined(CALLER_INPUTS)
    vehicle_imu_s imu{};
    imu.timestamp_sample = 101;
    imu.timestamp = 205;
    imu.delta_angle_dt = 4000;
    imu.delta_velocity_dt = 4100;
    imu.accel_device_id = 11;
    imu.gyro_device_id = 12;
    imu.accel_calibration_count = 13;
    imu.gyro_calibration_count = 14;
    imu.delta_velocity_clipping = 5;
    imu.delta_angle_clipping = 2;
    for (unsigned i = 0; i < 3; ++i)
    {
        imu.delta_angle[i] = float(i + 1) * .1F;
        imu.delta_velocity[i] = float(i + 4) * .2F;
    }
    if (witness & 1U)
    {
        imu.delta_angle[1] = -0.F;
        imu.delta_velocity[2] = NAN;
    }
    verify_module_decode_imu(imu);
    sensor_gps_s gps{};
    gps.timestamp_sample = 123;
    gps.device_id = 42;
    gps.latitude_deg = 25.;
    gps.longitude_deg = 121.;
    gps.altitude_msl_m = 44.;
    gps.altitude_ellipsoid_m = 66.;
    gps.vel_n_m_s = 1.F;
    gps.vel_e_m_s = 2.F;
    gps.vel_d_m_s = 3.F;
    gps.eph = .5F;
    gps.epv = .6F;
    gps.s_variance_m_s = .7F;
    gps.hdop = .8F;
    gps.vdop = .9F;
    gps.fix_type = 3;
    gps.satellites_used = 12;
    gps.vel_ned_valid = true;
    gps.spoofing_state = 2;
    verify_module_decode_gnss(gps);
    vehicle_magnetometer_s mag{};
    mag.timestamp_sample = 231;
    mag.device_id = 8;
    mag.calibration_count = 3;
    mag.magnetometer_ga[0] = .1F;
    mag.magnetometer_ga[1] = -.2F;
    mag.magnetometer_ga[2] = .3F;
    verify_module_decode_magnetic(mag);
    vehicle_air_data_s baro{};
    baro.timestamp_sample = 432;
    baro.baro_device_id = 9;
    baro.baro_alt_meter = 33.F;
    verify_module_decode_barometer(baro);
    vehicle_land_detected_s land{};
    land.timestamp = 71;
    land.landed = witness & 1U;
    land.at_rest = witness & 2U;
    land.in_ground_effect = witness & 4U;
    vehicle_status_s vehicle{};
    vehicle.timestamp = 72;
    vehicle.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
    vehicle.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
    verify_module_decode_context(land, vehicle);
#elif defined(CALLER_PUBLICATION)
    times = UINT64_MAX - 1;
    verify_module_publication_startup();

    Session session;
    session.validity.healthy = witness & 1U;
    session.validity.capabilities.attitude.available = witness & 2U;
    session.validity.gps_position = witness & 4U;
    session.validity.gps_velocity = witness & 8U;
    session.validity.height = witness & 16U;
    session.validity.vertical_velocity = witness & 32U;
    session.validity.navigation = witness & 64U;
    session.validity.magnetic = witness & 128U;
    session.validity.capabilities.horizontal_position.available = witness & 4U;
    session.validity.capabilities.horizontal_velocity.available = witness & 8U;
    session.validity.capabilities.global_position.available = witness & 64U;
    session.validity.capabilities.msl_altitude.available = witness & 16U;
    session.gnss.quality_result.invalid_fix = witness & 1U;
    session.gnss.quality_result.failures = {
        bool(witness & 1U),  bool(witness & 2U),  bool(witness & 4U),   bool(witness & 8U),   bool(witness & 16U),
        bool(witness & 32U), bool(witness & 64U), bool(witness & 128U), bool(witness & 256U), bool(witness & 512U)};
    session.initialized_value = true;
    session.heading_value = witness & 128U;
    session.frame.ready = true;
    session.preparation_ok = witness & 256U;
    session.body.geographic_available = true;
    session.body.msl_available = true;
    session.body.geographic = {25., 121., 100.};
    session.body.altitude_msl_m = 70.;
    session.origin.time_us = 40;
    session.origin.projection = {24., 120.};
    session.origin.altitude_msl_m = 60.;
    session.delayed_time = 90;
    session.output.sample.time_us = 20000;
    session.report.position_count = 5;
    session.report.velocity_count = 6;
    session.report.height_count = 7;
    session.report.vertical_velocity_count = 8;
    session.report.attitude_count = 9;
    session.report.odometry_count = 10;
    session.report.height_delta = -3.;
    session.report.vertical_velocity_delta = 4.;
    session.history.value = {31, 32, 3, 4};
    session.learning = {true, true};
    session.accelerometer.stable = witness & 1U;
    session.gyroscope.stable = witness & 2U;
    for (unsigned i = 0; i < 3; ++i)
    {
        session.body.position_n(i) = i + 1.;
        session.body.velocity_n(i) = i + 4.;
        session.nominal.b_a(i) = i * .1;
        session.nominal.b_g(i) = i * .2;
        session.variance.position(i) = i + .5;
        session.variance.velocity(i) = i + .25;
    }
    for (unsigned i = 0; i < 15; ++i)
    {
        session.diagonal.values[i] = .01 * (i + 1);
    }
    Api::imu_type imu{};
    for (unsigned i = 0; i < 3; ++i)
    {
        imu.angular_rate_b(i) = i + .5;
    }
    verify_module_attitude(session, 20010, witness & 512U);
    verify_module_navigation(session, imu, 20010, 0);
    verify_module_local(session, session.body, session.validity, session.variance, imu, 20010);
    vehicle_local_position_s local{};
    local.xy_valid = true;
    local.delta_z = -4.;
    local.z_reset_counter = 7;
    local.eph = .5;
    local.epv = .6;
    verify_module_global(session, session.body, session.validity, local, 20010);
    verify_module_odometry(session, session.body, session.validity, session.variance, imu, 20010);
    verify_module_flags(session, 20010);
    verify_module_status(session, 20010);
    verify_module_bias(session, 20010, session.validity.healthy);
    estimator_status_flags_s flags{};
    flags.cs_gnss_vel = true;
    flags.cs_baro_fault = true;
    flags.cs_mag_heading_consistent = true;
    flags.fs_bad_acc_clipping = true;
    flags.reject_yaw = true;
    verify_module_flag_bits(flags);
#elif defined(CALLER_REPLAY_PROTOCOL)
    Tick tick;
    tick.sample = {100, 7, {}};
    tick.imu.first = {100, 7, {}};
    tick.land.count = tick.gnss.count = tick.magnetic.count = 1000;
    tick.land.current = {90, 11, {}};
    tick.gnss.current = {0, 12, {95}};
    tick.magnetic.current = {0, 13, {96}};
    tick.owner.ready = witness & 1U;
    tick.owner.completion = witness & 2U;
    tick.owner.completed_fault = witness & 4U;
    tick.owner.report.fault = witness & 8U;
    tick.owner.report.initialized = true;
    tick.owner.report.capabilities.tilt_aligned = true;
    tick.owner.report.capabilities.heading.available = true;
    tick.owner.report.capabilities.global_position.available = true;
    tick.owner.request = {bool(witness & 16U), 19};
    tick.config.model_provider = witness & 32U;
    tick.kitti_prior = witness & 64U;
    tick.withdraw_magnetic = witness & 128U;
    Tick steps = tick;
    verify_replay_land_step(steps, 100);
    verify_replay_gnss_step(steps, 100);
    verify_replay_magnetic_step(steps, 100);
    verify_replay_tick(tick, witness & 256U);
#elif defined(CALLER_REPLAY_INPUTS)
    Rows rows{};
    rows.available = !(witness & 1U);
    rows.prefix_count = (witness & 2U) ? 1 : 0;
    rows.previous_time = 999;
    rows.values[0] = 1000;
    rows.values[1] = 4000;
    rows.values[2] = 4100;
    rows.values[3] = 1;
    rows.values[4] = 2;
    rows.values[5] = 3;
    rows.values[6] = .1;
    rows.values[7] = .2;
    rows.values[8] = .3;
    rows.values[9] = (witness & 4U) ? -1 : 3;
    rows.values[10] = 42;
    rows.values[11] = 43;
    rows.values[12] = 4;
    rows.values[13] = 5;
    if (witness & 8U)
    {
        rows.values[6] = NAN;
    }
    if (witness & 16U)
    {
        rows.values[1] = 0;
    }
    if (witness & 32U)
    {
        rows.previous_time = 1000;
    }
    verify_replay_imu(rows);
    rows.values[1] = 42;
    rows.values[14] = 3;
    rows.values[15] = 12;
    rows.values[16] = 1;
    rows.values[17] = 0;
    verify_replay_gnss(rows);
    rows.values[2] = 3;
    verify_replay_magnetic(rows);
    rows.values[1] = 1;
    rows.values[2] = -1;
    verify_replay_land(rows);
    for (double value : {-0., 0., 1., -1., 3.5, 4294967295., 4294967296., 9007199254740991., 9007199254740992.,
                         double(NAN), double(INFINITY)})
    {
        verify_replay_metadata(value, 0, 255);
        verify_replay_integrality(value);
    }
#elif defined(CALLER_REPLAY_INITIALIZE)
    Controls c{};
    c.startup = witness & 1U;
    c.timing = witness & 2U;
    c.gravity = witness & 4U;
    c.magnetic = witness & 8U;
    c.positions = witness & 16U;
    c.quaternion = witness & 32U;
    c.navigation = witness & 64U;
    c.prior_exists = witness & 128U;
    c.first_row = true;
    c.second_row = witness & 256U;
    c.first_time = 1000;
    c.row[0] = 1000;
    c.row[1] = 1.;
    for (unsigned i = 5; i < 21; ++i)
    {
        c.row[i] = i * .1;
    }
    Configuration config{};
    config.parameters.estimator = {1e-12, 1e-12};
    config.timing = 14;
    config.magnetic = 17;
    verify_replay_initialize(c, config, witness & 512U);
#elif defined(CALLER_REPLAY_OUTPUT)
    Session session{};
    session.body.geographic = {25, 121, 100};
    session.body.geographic_available = true;
    session.availability.global_position.available = witness & 1U;
    session.availability.horizontal_velocity.available = witness & 2U;
    session.availability.vertical_velocity.available = witness & 4U;
    session.availability.vertical_position.available = witness & 8U;
    session.availability.attitude.available = witness & 16U;
    Geometry geometry{};
    geometry.origin_ok = witness & 32U;
    geometry.transform_ok = witness & 64U;
    for (unsigned i = 0; i < 3; ++i)
    {
        geometry.translation(i) = i + 10.;
        geometry.rotated(i) = i + 20.;
        session.body.velocity_n(i) = i + 30.;
        session.nominal.b_a(i) = i + .1;
        session.nominal.b_g(i) = i + .2;
    }
    for (unsigned i = 0; i < 4; ++i)
    {
        session.body.q_nb.q(i) = i + .25;
    }
    verify_replay_current(session, geometry, witness & 128U, 42, 1000, 5);
#elif defined(CALLER_REPLAY_CONFIGURATION)
    Dictionary d{};
    for (unsigned i = 0; i < 32; ++i)
    {
        d.values[i] = i + .125;
    }
    for (unsigned i : {0U, 1U, 2U, 29U, 30U})
    {
        d.values[i] = bool(witness & (1U << (i % 10)));
    }
    d.values[25] = witness;
    d.values[26] = 12;
    d.values[27] = 10000000;
    d.values[28] = 3;
    d.values[31] = 100000;
    bool const kitti = witness & 1U;
    d.present = kitti ? UINT32_MAX : 0x7fffffffU;
    d.unknown = witness & 2U;
    d.identity = 1234;
    if (witness & 4U)
    {
        d.present &= ~(1U << 10);
    }
    verify_replay_configuration(d, kitti);
#else
#error Select a native caller boundary
#endif
}
