// SPDX-License-Identifier: BSD-3-Clause
#include "FormalEskf.hpp"
#include "ModuleTest.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <string_view>
#include <unistd.h>
#include <px4_platform_common/param.h>

namespace formal_eskf::testing
{
namespace
{
namespace profile = formal_eskf::px4::profile;

template <typename Value> void set_parameter(char const * name, Value value)
{
    expect(param_set_no_notification(param_find(name), &value) == 0, "set a real PX4 parameter");
}

void apply_request(FormalEskf & filter)
{
    uORB::Publication<parameter_update_s> publication{ORB_ID(parameter_update)};
    parameter_update_s update{};
    update.timestamp = clock_us;
    expect(publication.publish(update), "publish the actual parameter-update event");
    filter.Run();
}

void seed(FormalEskf & filter)
{
    uORB::Publication<vehicle_imu_s> publication{ORB_ID(vehicle_imu)};
    vehicle_imu_s sample{};
    clock_us += 4000;
    sample.timestamp = clock_us;
    sample.timestamp_sample = clock_us;
    sample.delta_angle_dt = 4000;
    sample.delta_velocity_dt = 4000;
    sample.delta_velocity[2] = -0.0392266f;
    sample.accel_device_id = 101;
    sample.gyro_device_id = 102;
    expect(publication.publish(sample), "publish a real stationary IMU record");
    filter.Run();
    expect(filter.m_session.initialized() && !filter.m_session.fault(), "Run seeds the actual INS session");
}

void expect_controls(FormalEskf const & filter, std::int32_t fusion, std::int32_t checks)
{
    auto const & controls = filter.m_session.gnss_controls();
    expect(controls.fusion.horizontal_position == bool(fusion & 1) && controls.fusion.height == bool(fusion & 2) &&
               controls.fusion.velocity == bool(fusion & 4),
           "effective fusion selectors match the complete accepted request");
    auto const & c = controls.checks;
    std::array const enabled{
        c.satellites,       c.pdop,           c.horizontal_accuracy, c.vertical_accuracy, c.speed_accuracy,
        c.horizontal_drift, c.vertical_drift, c.horizontal_speed,    c.vertical_speed,    c.spoofed};
    for (unsigned bit = 0; bit < enabled.size(); ++bit)
    {
        expect(enabled[bit] == bool(checks & (1 << bit)), "effective check bits preserve their specified ordering");
    }
}

void expect_unseeded(FormalEskf const & filter, bool accepted)
{
    expect(filter.m_imu_sub.registered() == accepted, "invalid startup never registers the processing callback");
    expect(!filter.m_session.initialized() && filter.m_session.fusion_time_us() == 0,
           "configuration alone never produces an estimate");
}
} // namespace

// TC-PX4-SENSOR-INPUT-03: direct-250 startup boundary partitions.
void configuration_boundaries()
{
    struct IntegerSetting
    {
        char const * name;
        std::int32_t value;
        bool accepted;
    };

    constexpr IntegerSetting integers[] = {
        {"FESKF_DT_US", -1, false},           {"FESKF_DT_US", 0, false},           {"FESKF_DT_US", 3999, false},
        {"FESKF_DT_US", 4000, true},          {"FESKF_DT_US", 4001, false},        {"FESKF_DT_US", INT32_MAX, false},
        {"FESKF_DELAY_MS", 0, false},         {"FESKF_DELAY_MS", 152, false},      {"FESKF_DELAY_MS", 153, true},
        {"FESKF_DELAY_MS", 200, true},        {"FESKF_DELAY_MS", 239, true},       {"FESKF_DELAY_MS", 240, false},
        {"FESKF_DELAY_MS", INT32_MAX, false}, {"FESKF_GPS_DLY", -1, false},        {"FESKF_GPS_DLY", 0, true},
        {"FESKF_GPS_DLY", 47, true},          {"FESKF_GPS_DLY", 48, false},        {"FESKF_GPS_DLY", INT32_MAX, false},
        {"FESKF_MAG_DLY", -1, false},         {"FESKF_MAG_DLY", 0, true},          {"FESKF_MAG_DLY", 97, true},
        {"FESKF_MAG_DLY", 98, false},         {"FESKF_MAG_DLY", INT32_MAX, false}, {"FESKF_BARO_DLY", -1, false},
        {"FESKF_BARO_DLY", 0, true},          {"FESKF_BARO_DLY", 97, true},        {"FESKF_BARO_DLY", 98, false},
        {"FESKF_BARO_DLY", INT32_MAX, false}, {"FESKF_GRAV_EN", -1, false},        {"FESKF_GRAV_EN", 0, true},
        {"FESKF_GRAV_EN", 1, true},           {"FESKF_GRAV_EN", 2, false},         {"FESKF_DECL_TYPE", -1, false},
        {"FESKF_DECL_TYPE", 0, true},         {"FESKF_DECL_TYPE", 1, true},        {"FESKF_DECL_TYPE", 2, true},
        {"FESKF_DECL_TYPE", 3, true},         {"FESKF_DECL_TYPE", 4, false},       {"FESKF_GPS_CTRL", -1, false},
        {"FESKF_GPS_CTRL", 0, true},          {"FESKF_GPS_CTRL", 7, true},         {"FESKF_GPS_CTRL", 8, false},
        {"FESKF_GPS_CHECK", -1, false},       {"FESKF_GPS_CHECK", 0, true},        {"FESKF_GPS_CHECK", 1023, true},
        {"FESKF_GPS_CHECK", 1024, false},
    };
    for (auto const & setting : integers)
    {
        std::int32_t saved{};
        expect(param_get(param_find(setting.name), &saved) == 0, "read startup baseline");
        set_parameter(setting.name, setting.value);
        FormalEskf filter;
        bool const accepted = filter.init();
        std::printf("Startup %s=%d expected=%s\n", setting.name, int(setting.value),
                    setting.accepted ? "accept" : "reject");
        expect(accepted == setting.accepted, "integer boundary matches the direct-250 configuration contract");
        expect_unseeded(filter, setting.accepted);
        if (accepted)
        {
            auto const timing = filter.m_session.imu_history().configuration();
            std::string_view const name = setting.name;
            if (name == "FESKF_DELAY_MS")
            {
                expect(timing.minimum_lag_us == std::uint64_t(setting.value) * 1000 &&
                           timing.imu_length == (setting.value == 153   ? 42U
                                                 : setting.value == 239 ? 64U
                                                                        : 54U),
                       "delay units and independently enumerated retained lengths reach the owner");
            }
            if (name == "FESKF_GPS_DLY" || name == "FESKF_MAG_DLY" || name == "FESKF_BARO_DLY")
            {
                auto const actual = name == "FESKF_GPS_DLY"   ? timing.gnss_delay_us
                                    : name == "FESKF_MAG_DLY" ? timing.magnetic_delay_us
                                                              : timing.barometer_delay_us;
                expect(actual == std::uint64_t(setting.value) * 1000,
                       "residual delay is converted to microseconds once");
            }
            if (name == "FESKF_GRAV_EN")
            {
                expect(filter.m_session.m_gravity_enabled == (setting.value != 0 && profile::gravity::enabled),
                       "gravity build exclusion takes precedence over the startup switch");
            }
            if (name == "FESKF_DECL_TYPE")
            {
                auto const & magnetic = filter.m_session.m_magnetic_settings;
                expect(magnetic.geographic_heading == bool(setting.value & 1) &&
                           magnetic.saved_heading == bool(setting.value & 2),
                       "declination source bits reach their independently named settings");
            }
        }
        set_parameter(setting.name, saved);
    }

    constexpr char const * floating[] = {"FESKF_MAG_DECL",  "FESKF_IMU_POS_X", "FESKF_IMU_POS_Y", "FESKF_IMU_POS_Z",
                                         "FESKF_GPS_POS_X", "FESKF_GPS_POS_Y", "FESKF_GPS_POS_Z"};
    for (unsigned field = 0; field < std::size(floating); ++field)
    {
        char const * name = floating[field];
        float saved{};
        expect(param_get(param_find(name), &saved) == 0, "read floating startup baseline");
        float const limit = field == 0 ? 180.f : 10.f;
        float const infinity = std::numeric_limits<float>::infinity();
        for (float value : {0.f, -limit, limit, std::nextafter(-limit, -infinity), std::nextafter(limit, infinity),
                            -infinity, infinity, std::numeric_limits<float>::quiet_NaN()})
        {
            bool const expected = std::isfinite(value) && std::abs(value) <= limit;
            set_parameter(name, value);
            FormalEskf filter;
            bool const accepted = filter.init();
            std::printf("Startup %s=%g expected=%s\n", name, double(value), expected ? "accept" : "reject");
            expect(accepted == expected, "floating boundary matches the adapter domain");
            expect_unseeded(filter, expected);
            if (accepted && field == 0)
            {
                expect(std::abs(filter.m_session.m_magnetic_settings.saved_declination -
                                double(value) * std::numbers::pi / 180) < 1e-14,
                       "east-positive saved degrees reach the owner in radians");
            }
            else if (accepted)
            {
                auto const & positions = filter.m_session.m_sensor_positions;
                auto const & vector = field <= 3 ? positions.imu_b : positions.gnss_b;
                expect(vector((field - 1) % 3) == double(value), "FRD mounting coordinate retains its axis and metres");
            }
        }
        set_parameter(name, saved);
    }
}

// TC-R-NAV-CONFIG-03 / TC-R-GNSS-CONTROL-07: parameter storage is not effective readback.
void configuration_precedence()
{
    auto const fusion_handle = param_find("FESKF_GPS_CTRL");
    auto const check_handle = param_find("FESKF_GPS_CHECK");
    // At this PX4 revision param_reset returns whether an override existed,
    // despite the header describing a success code. Check the effective values below.
    (void)param_reset(fusion_handle);
    (void)param_reset(check_handle);
    {
        FormalEskf filter;
        expect(filter.init(), "start with packaged defaults");
        auto const controls = filter.m_session.gnss_controls();
        expect(controls.fusion == profile::gnss::fusion && controls.checks == profile::gnss::quality.enabled_checks,
               "Kconfig defaults reach the session when there is no saved override");
    }

    std::int32_t default_fusion{}, default_checks{};
    expect(param_get(fusion_handle, &default_fusion) == 0 && param_get(check_handle, &default_checks) == 0,
           "read the packaged defaults before saving overrides");

    set_parameter("FESKF_GPS_CTRL", std::int32_t{4});
    set_parameter("FESKF_GPS_CHECK", std::int32_t{513});
    char filename[] = "/tmp/formal-eskf-parameters-XXXXXX";
    int const saved_parameters = mkstemp(filename);
    expect(saved_parameters >= 0, "create an isolated PX4 parameter file");
    if (saved_parameters < 0)
    {
        return;
    }
    expect(param_export(filename, nullptr) == 0, "export real PX4 saved parameter values");
    expect(unlink(filename) == 0, "remove the temporary pathname while retaining the import descriptor");
    (void)param_reset(fusion_handle);
    (void)param_reset(check_handle);
    std::int32_t reset_fusion{}, reset_checks{};
    expect(param_get(fusion_handle, &reset_fusion) == 0 && param_get(check_handle, &reset_checks) == 0 &&
               reset_fusion == default_fusion && reset_checks == default_checks,
           "reset actually clears both in-memory saved overrides before importing");
    expect(param_import(saved_parameters) == 0, "restore saved overrides through PX4 parameter import");
    expect(close(saved_parameters) == 0, "close the isolated parameter file");

    FormalEskf filter;
    expect(filter.init(), "saved selectors permit startup");
    expect_controls(filter, 4, 513);
    seed(filter);

    auto previous = filter.m_session.configuration();
    set_parameter("FESKF_GPS_CTRL", std::int32_t{3});
    set_parameter("FESKF_GPS_CHECK", std::int32_t{258});
    expect_controls(filter, 4, 513);
    expect(filter.m_session.configuration().controls_revision == previous.controls_revision,
           "storage writes alone do not change accepted controls");
    apply_request(filter);
    expect_controls(filter, 3, 258);
    auto accepted = filter.m_session.configuration();
    expect(accepted.id == previous.id && accepted.controls_revision == previous.controls_revision + 1 &&
               accepted.controls_after_fusion_us == filter.m_session.diagnostics(clock_us).completed_fusion_us,
           "Run records one complete accepted change at its owner boundary");

    apply_request(filter);
    expect(filter.m_session.configuration().revision == accepted.revision &&
               filter.m_session.configuration().controls_revision == accepted.controls_revision,
           "repeating an effective request is idempotent");

    for (auto const pair : {std::array<std::int32_t, 2>{-1, 0}, {8, 0}, {0, -1}, {0, 1024}})
    {
        auto const rejected = filter.m_gnss_control_rejections;
        set_parameter("FESKF_GPS_CTRL", pair[0]);
        set_parameter("FESKF_GPS_CHECK", pair[1]);
        apply_request(filter);
        expect_controls(filter, 3, 258);
        auto const actual = filter.m_session.configuration();
        expect(filter.m_gnss_control_rejections == rejected + 1 && actual.id == accepted.id &&
                   actual.revision == accepted.revision && actual.controls_revision == accepted.controls_revision &&
                   actual.controls_after_fusion_us == accepted.controls_after_fusion_us,
               "invalid pair preserves both effective fields and all accepted identity fields");
    }
}

// TC-PX4-SENSOR-INPUT-03: replacement instance, not live reload, adopts restart-only parameters.
void configuration_restart()
{
    {
        FormalEskf filter;
        expect(filter.init(), "start original instance");
        seed(filter);
        auto const identity = filter.m_session.configuration();
        auto const latest = filter.m_session.imu_history().latest_time_us();
        auto const seed_time = filter.m_session.m_seed_time_us;
        auto const initial_gravity = filter.m_session.m_gravity_enabled;
        auto const initial_magnetic = filter.m_session.m_magnetic_settings;

        set_parameter("FESKF_DT_US", std::int32_t{3999});
        set_parameter("FESKF_DELAY_MS", std::int32_t{220});
        set_parameter("FESKF_GPS_DLY", std::int32_t{10});
        set_parameter("FESKF_MAG_DLY", std::int32_t{11});
        set_parameter("FESKF_BARO_DLY", std::int32_t{12});
        set_parameter("FESKF_GRAV_EN", std::int32_t{0});
        set_parameter("FESKF_DECL_TYPE", std::int32_t{2});
        set_parameter("FESKF_MAG_DECL", 15.f);
        set_parameter("FESKF_IMU_POS_X", 0.25f);
        set_parameter("FESKF_IMU_POS_Y", -0.5f);
        set_parameter("FESKF_IMU_POS_Z", 0.75f);
        set_parameter("FESKF_GPS_POS_X", -1.25f);
        set_parameter("FESKF_GPS_POS_Y", 1.5f);
        set_parameter("FESKF_GPS_POS_Z", -1.75f);
        apply_request(filter);
        auto const timing = filter.m_session.imu_history().configuration();
        expect(timing.minimum_lag_us == 200000 && timing.imu_length == 54 && timing.gnss_delay_us == 0 &&
                   timing.magnetic_delay_us == 0 && timing.barometer_delay_us == 0,
               "live notification cannot retime populated histories");
        expect(filter.m_session.configuration().revision == identity.revision &&
                   filter.m_session.imu_history().latest_time_us() == latest &&
                   filter.m_session.m_seed_time_us == seed_time &&
                   filter.m_session.m_gravity_enabled == initial_gravity &&
                   filter.m_session.m_magnetic_settings.saved_declination == initial_magnetic.saved_declination &&
                   filter.m_session.m_magnetic_settings.geographic_heading == initial_magnetic.geographic_heading,
               "live notification preserves seed, effective configuration and magnetic/gravity policy");
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            expect(filter.m_session.m_sensor_positions.imu_b(axis) == 0 &&
                       filter.m_session.m_sensor_positions.gnss_b(axis) == 0,
                   "both installation points remain frozen");
        }
    }

    {
        FormalEskf invalid;
        expect(!invalid.init(), "restart rejects stored period that disagrees with the compiled rate");
        expect_unseeded(invalid, false);
    }
    set_parameter("FESKF_DT_US", std::int32_t{4000});

    FormalEskf replacement;
    expect(replacement.init(), "a new instance validates the stored restart-only settings");
    expect_unseeded(replacement, true);
    auto const timing = replacement.m_session.imu_history().configuration();
    expect(timing.minimum_lag_us == 220000 && timing.imu_length == 59 && timing.gnss_delay_us == 10000 &&
               timing.magnetic_delay_us == 11000 && timing.barometer_delay_us == 12000,
           "replacement adopts all delay conversions and the corresponding history length");
    auto const & magnetic = replacement.m_session.m_magnetic_settings;
    expect(!replacement.m_session.m_gravity_enabled && !magnetic.geographic_heading && magnetic.saved_heading &&
               std::abs(magnetic.saved_declination - std::numbers::pi / 12) < 1e-14,
           "replacement adopts gravity and saved declination independently of old live state");
    constexpr double imu[] = {0.25, -0.5, 0.75}, gps[] = {-1.25, 1.5, -1.75};
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        expect(replacement.m_session.m_sensor_positions.imu_b(axis) == imu[axis] &&
                   replacement.m_session.m_sensor_positions.gnss_b(axis) == gps[axis],
               "replacement adopts all six mounting coordinates");
    }
    seed(replacement);
}
} // namespace formal_eskf::testing
