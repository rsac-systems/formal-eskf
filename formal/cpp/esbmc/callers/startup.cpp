// SPDX-License-Identifier: BSD-3-Clause
#include <string.h>
#include <cstdint>
#include "../support.hpp"
#include "../../../../integrations/px4/module/DeploymentProfile.hpp"

extern bool nondet_bool();
extern std::int32_t nondet_int32();
extern float nondet_float();
extern double nondet_double();
extern std::uint64_t nondet_time();

template <typename... Args> void proof_error(char const *, Args...) {}

#define PX4_ERR proof_error

namespace
{
namespace profile = formal_eskf::px4::profile;
using Timing = formal_eskf::runtime::TimingParameters;
using Controls = formal_eskf::runtime::GnssControls;
using Vector = formal_eskf::linalg::Vector<formal_eskf::verification::FixedArrayLinalg<double>, 3>;

struct Positions
{
    Vector imu_b, gnss_b;
};

struct Magnetic
{
    bool geographic_heading, saved_heading;
    double saved_declination;
};

enum Key : unsigned
{
    dt,
    delay,
    gps_delay,
    mag_delay,
    baro_delay,
    fusion,
    checks,
    gravity,
    declination_type,
    declination,
    imu_x,
    gps_x,
    imu_y,
    gps_y,
    imu_z,
    gps_z,
    key_count
};

struct Parameter
{
    std::int32_t integer{};
    float real{};
    bool available{};
    unsigned reads{};
} parameters[key_count];

char const * const names[key_count] = {"FESKF_DT_US",     "FESKF_DELAY_MS",  "FESKF_GPS_DLY",   "FESKF_MAG_DLY",
                                       "FESKF_BARO_DLY",  "FESKF_GPS_CTRL",  "FESKF_GPS_CHECK", "FESKF_GRAV_EN",
                                       "FESKF_DECL_TYPE", "FESKF_MAG_DECL",  "FESKF_IMU_POS_X", "FESKF_GPS_POS_X",
                                       "FESKF_IMU_POS_Y", "FESKF_GPS_POS_Y", "FESKF_IMU_POS_Z", "FESKF_GPS_POS_Z"};

unsigned param_find(char const * name)
{
    for (unsigned i = 0; i < key_count; ++i)
    {
        if (::strcmp(name, names[i]) == 0)
        {
            return i;
        }
    }
    __ESBMC_assert(false, "Every startup parameter has a reviewed named key");
    return 0;
}

int param_get(unsigned key, std::int32_t * value)
{
    __ESBMC_assert(key < declination && parameters[key].reads++ == 0,
                   "Each integer parameter is read once with the correct type");
    if (!parameters[key].available)
    {
        return -1;
    }
    *value = parameters[key].integer;
    return 0;
}

int param_get(unsigned key, float * value)
{
    __ESBMC_assert(key >= declination && key < key_count && parameters[key].reads++ == 0,
                   "Each float parameter is read once with the correct type");
    if (!parameters[key].available)
    {
        return -1;
    }
    *value = parameters[key].real;
    return 0;
}

bool defaults_ok[2];
unsigned defaults_written[2];

int param_set_default_value(unsigned key, std::int32_t const * value)
{
    __ESBMC_assert(key == fusion || key == checks, "Only GNSS controls have startup defaults");
    unsigned const index = key - fusion;
    ++defaults_written[index];
    __ESBMC_assert(*value == (key == fusion ? (int(profile::gnss::fusion.horizontal_position) |
                                               (int(profile::gnss::fusion.height) << 1) |
                                               (int(profile::gnss::fusion.velocity) << 2))
                                            : profile::gnss::encode_checks(profile::gnss::quality.enabled_checks)),
                   "GNSS defaults use the declared profile selections");
    return defaults_ok[index] ? 0 : -1;
}

bool mutex_ok;
unsigned mutex_calls;

int pthread_mutex_init(unsigned *, void *)
{
    ++mutex_calls;
    return mutex_ok ? 0 : -1;
}

std::uint64_t clock_time;

std::uint64_t hrt_absolute_time() { return clock_time; }

bool same(double a, double b)
{
    return (a == b && (a != 0. || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

double radian_result, radian_input;
unsigned radian_calls;

namespace math
{
double radians(double degrees)
{
    ++radian_calls;
    radian_input = degrees;
    return radian_result;
}
} // namespace math

struct Session
{
    bool accepted[5]{}, startup_ok{}, controls_ready{};
    unsigned calls[5]{};

    struct Configuration
    {
        char const * error{};
    } config;

    Configuration const & configuration() const { return config; }

    bool gnss_controls_ready() const { return controls_ready; }

    bool configure_timing(Timing const & timing)
    {
        ++calls[0];
        __ESBMC_assert(timing.filter_interval_us == parameters[dt].integer &&
                           timing.fusion_delay_ms == parameters[delay].integer &&
                           timing.gnss_delay_ms == parameters[gps_delay].integer &&
                           timing.magnetic_delay_ms == parameters[mag_delay].integer &&
                           timing.barometer_delay_ms == parameters[baro_delay].integer,
                       "Timing parameters retain each original signed unit and destination");
        return accepted[0];
    }

    bool configure_gnss(Controls const & controls)
    {
        ++calls[1];
        auto const f = parameters[fusion].integer, c = parameters[checks].integer;
        __ESBMC_assert(controls.fusion.horizontal_position == bool(f & 1) && controls.fusion.height == bool(f & 2) &&
                           controls.fusion.velocity == bool(f & 4),
                       "GNSS fusion bits reach the named selections");
        auto const & q = controls.checks;
        __ESBMC_assert(q.satellites == bool(c & 1) && q.pdop == bool(c & 2) && q.horizontal_accuracy == bool(c & 4) &&
                           q.vertical_accuracy == bool(c & 8) && q.speed_accuracy == bool(c & 16) &&
                           q.horizontal_drift == bool(c & 32) && q.vertical_drift == bool(c & 64) &&
                           q.horizontal_speed == bool(c & 128) && q.vertical_speed == bool(c & 256) &&
                           q.spoofed == bool(c & 512),
                       "Every GNSS quality bit reaches its named check");
        return accepted[1];
    }

    bool configure_gravity(bool enabled)
    {
        ++calls[2];
        __ESBMC_assert(enabled == (profile::gravity::enabled && parameters[gravity].integer == 1),
                       "Runtime gravity control cannot bypass the build-time setting");
        return accepted[2];
    }

    bool startup_valid() const { return startup_ok; }

    bool configure_magnetic(Magnetic const & magnetic)
    {
        ++calls[3];
        __ESBMC_assert(magnetic.geographic_heading == bool(parameters[declination_type].integer & 1) &&
                           magnetic.saved_heading == bool(parameters[declination_type].integer & 2) &&
                           radian_calls == 1 && same(radian_input, double(parameters[declination].real)) &&
                           same(magnetic.saved_declination, radian_result),
                       "Magnetic selections and degree-to-radian result reach their original fields");
        return accepted[3];
    }

    bool configure_sensor_positions(Positions const & positions)
    {
        ++calls[4];
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            __ESBMC_assert(same(positions.imu_b(axis), double(parameters[imu_x + 2 * axis].real)) &&
                               same(positions.gnss_b(axis), double(parameters[gps_x + 2 * axis].real)),
                           "Every sensor position retains its body axis and sensor identity");
        }
        return accepted[4];
    }
};

struct parameter_update_s
{
};

struct FormalEskf
{
    using SensorPositions = Positions;
    Session m_session;
    bool m_diagnostics_ready{}, publications_ok{}, diagnostics{}, prepared{}, scheduled{};
    unsigned m_diagnostics_mutex{};
    void * m_cycle_perf{};
    void * m_output_perf{};
    void * m_fusion_perf{};

    struct Subscription
    {
        bool success{}, registered{};

        bool registerCallback()
        {
            registered = true;
            return success;
        }
    } m_imu_sub;

    struct ParameterSubscription
    {
        bool changed{};

        bool update(parameter_update_s *) { return changed; }
    } m_parameter_sub;

    bool m_gnss_controls_pending{};
    std::uint64_t m_gnss_control_rejections{};

    bool prepare_publications()
    {
        prepared = true;
        return publications_ok;
    }

    void update_diagnostics(std::uint64_t now)
    {
        __ESBMC_assert(prepared && publications_ok && !m_imu_sub.registered && now == clock_time,
                       "Initial diagnostics precede callback registration and follow prepared publications");
        diagnostics = true;
    }

    void ScheduleNow()
    {
        __ESBMC_assert(diagnostics && m_imu_sub.registered && m_imu_sub.success,
                       "Scheduling requires a ready snapshot and successful callback registration");
        scheduled = true;
    }

    bool load_timing_parameters();
    bool load_gnss_controls();
    bool load_magnetic_parameters();
    bool load_sensor_positions();
    bool load_startup_parameters();
    void refresh_gnss_controls();
    bool init();
};

#include "px4_startup_current.inc"

void initialize(FormalEskf & module)
{
    for (auto & parameter : parameters)
    {
        parameter = {nondet_int32(), nondet_float(), nondet_bool(), 0};
    }
    for (unsigned i = 0; i < 5; ++i)
    {
        module.m_session.accepted[i] = nondet_bool();
    }
    module.m_session.startup_ok = nondet_bool();
    module.m_session.controls_ready = nondet_bool();
    radian_result = nondet_double();
    radian_calls = 0;
    mutex_calls = 0;
    defaults_ok[0] = nondet_bool();
    defaults_ok[1] = nondet_bool();
    defaults_written[0] = 0;
    defaults_written[1] = 0;
}

bool gnss_admissible()
{
    return parameters[fusion].available && parameters[checks].available && parameters[fusion].integer >= 0 &&
           parameters[fusion].integer <= 7 && parameters[checks].integer >= 0 && parameters[checks].integer <= 1023;
}
} // namespace

extern "C" void verify_module_startup_current()
{
    FormalEskf module;
    initialize(module);
    module.m_diagnostics_ready = nondet_bool();
    bool const was_ready = module.m_diagnostics_ready;
    mutex_ok = nondet_bool();
    int resources[3]{};
    module.m_cycle_perf = nondet_bool() ? &resources[0] : nullptr;
    module.m_output_perf = nondet_bool() ? &resources[1] : nullptr;
    module.m_fusion_perf = nondet_bool() ? &resources[2] : nullptr;
    module.publications_ok = nondet_bool();
    module.m_imu_sub.success = nondet_bool();
    clock_time = nondet_time();

    bool const resources_ok =
        (was_ready || mutex_ok) && module.m_cycle_perf && module.m_output_perf && module.m_fusion_perf;
    bool timing_ok = resources_ok;
    for (unsigned i = dt; i <= baro_delay; ++i)
    {
        timing_ok = timing_ok && parameters[i].available;
    }
    bool const gnss_entered = timing_ok && module.m_session.accepted[0] && defaults_ok[0] && defaults_ok[1];
    bool const gravity_entered = gnss_entered && gnss_admissible() && module.m_session.accepted[1];
    bool const gravity_ok = gravity_entered && parameters[gravity].available && parameters[gravity].integer >= 0 &&
                            parameters[gravity].integer <= 1;
    bool const magnetic_entered = gravity_ok && module.m_session.accepted[2] && module.m_session.startup_ok;
    bool const magnetic_ok = magnetic_entered && parameters[declination_type].available &&
                             parameters[declination].available && parameters[declination_type].integer >= 0 &&
                             parameters[declination_type].integer <= 3 && std::isfinite(parameters[declination].real) &&
                             std::abs(parameters[declination].real) <= 180.f;
    bool positions_ok = magnetic_ok && module.m_session.accepted[3];
    for (unsigned i = imu_x; i < key_count; ++i)
    {
        positions_ok = positions_ok && parameters[i].available && std::isfinite(parameters[i].real) &&
                       std::abs(parameters[i].real) <= profile::maximum_sensor_position_m;
    }
    bool const configured = positions_ok && module.m_session.accepted[4];

    bool const result = module.init();

    __ESBMC_assert(result == (configured && module.publications_ok && module.m_imu_sub.success) &&
                       module.scheduled == result,
                   "Initialization succeeds exactly after every required configuration and resource gate");
    __ESBMC_assert(mutex_calls == unsigned(!was_ready) && module.m_diagnostics_ready == (was_ready || mutex_ok),
                   "Mutex initialization neither repeats nor fabricates readiness");
    __ESBMC_assert(module.prepared == configured && module.diagnostics == (configured && module.publications_ok) &&
                       module.m_imu_sub.registered == module.diagnostics,
                   "Failed startup never registers a sensor callback; registration failure retains prepared state");
    __ESBMC_assert(module.m_session.calls[0] == unsigned(timing_ok) &&
                       module.m_session.calls[1] == unsigned(gnss_entered && gnss_admissible()) &&
                       module.m_session.calls[2] == unsigned(gravity_ok) &&
                       module.m_session.calls[3] == unsigned(magnetic_ok) &&
                       module.m_session.calls[4] == unsigned(positions_ok),
                   "Every downstream configuration obeys prefix failure precedence and occurs once");
}

extern "C" void verify_module_gnss_refresh()
{
    FormalEskf module;
    initialize(module);
    module.m_gnss_controls_pending = nondet_bool();
    module.m_parameter_sub.changed = nondet_bool();
    module.m_gnss_control_rejections = nondet_time();
    auto const previous = module.m_gnss_control_rejections;
    bool const pending = module.m_gnss_controls_pending || module.m_parameter_sub.changed;
    bool const ready = module.m_session.controls_ready;
    bool const accepted = gnss_admissible() && module.m_session.accepted[1];

    module.refresh_gnss_controls();

    __ESBMC_assert(
        module.m_gnss_controls_pending == (pending && !ready) &&
            module.m_session.calls[1] == unsigned(pending && ready && gnss_admissible()) &&
            module.m_gnss_control_rejections == previous + std::uint64_t(pending && ready && !accepted),
        "Live GNSS update waits for readiness, consumes one receipt and reports failure without retrying it");
}
