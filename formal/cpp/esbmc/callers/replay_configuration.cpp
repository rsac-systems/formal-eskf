// SPDX-License-Identifier: BSD-3-Clause
// Complete replay configuration body; the host settings parser is an explicit
// unique finite-value dictionary contract, not an implementation of CSV/STL.
#include "../support.hpp"
#include <initializer_list>
#include <utility>
#include <cstdint>
#include <string.h>
#include <formal_eskf/runtime/history/timing.hpp>
extern bool nondet_bool();
extern double nondet_double();
extern unsigned nondet_unsigned();
extern std::uint64_t nondet_time();

namespace
{
struct ReplayFailure
{
};

struct Path
{
};

struct Mask
{
    bool b0{}, b1{}, b2{}, b3{}, b4{}, b5{}, b6{}, b7{}, b8{}, b9{};
};

struct Parameters
{
    struct Settings
    {
        struct Gnss
        {
            double gate_sigma{}, minimum_position_noise_m{}, minimum_velocity_noise_m_s{}, maximum_position_noise_m{};
        } gnss;

        struct Magnetic
        {
            double noise_variance{}, gate_sigma{}, heading_noise_rad{}, acceleration_limit_m_s2{};

            struct Field
            {
                double strength_tolerance{}, inclination_tolerance{};
            } field;

            struct Checks
            {
                bool strength{}, inclination{}, force_model{};
            } checks;
        } magnetic;

        struct Limits
        {
            double accelerometer{}, gyroscope{};
        } bias_limits;

        struct Imu
        {
            double nominal_interval_s{};
        } imu;
    } settings;

    struct Quality
    {
        double maximum_pdop{}, maximum_horizontal_accuracy{}, maximum_vertical_accuracy{}, maximum_speed_accuracy{},
            maximum_horizontal_drift{}, maximum_vertical_drift{};
        Mask enabled_checks;
        std::uint8_t minimum_satellites{};
        std::uint64_t minimum_health_time_us{};
    } gnss_quality;

    struct Learning
    {
        double maximum_specific_force{}, maximum_angular_rate{}, decay_time_constant{};
        bool accelerometer_enabled{}, gyroscope_enabled{};
    } bias_learning;

    struct Height
    {
        Settings::Limits bias_limits;
    } height;

    struct Observation
    {
        formal_eskf::runtime::ImuTiming imu;
        std::uint32_t gnss_spacing_us{}, magnetic_spacing_us{}, barometer_spacing_us{};
    } observation_timing;

    struct Output
    {
        formal_eskf::runtime::ImuTiming timing;
        double nominal_interval_s{};
    } output;

    std::uint64_t configuration_id{};
};

struct Configuration
{
    Parameters parameters;
    formal_eskf::runtime::TimingParameters timing;

    struct Magnetic
    {
        bool model_heading{}, saved_heading{};
        double declination{};
    } magnetic;

    bool model_provider{};
};

char const * names[] = {"model_provider",
                        "model_heading",
                        "saved_heading",
                        "declination_rad",
                        "gnss_gate",
                        "position_noise",
                        "velocity_noise",
                        "position_noise_limit",
                        "maximum_pdop",
                        "maximum_eph",
                        "maximum_epv",
                        "maximum_sacc",
                        "maximum_hdrift",
                        "maximum_vdrift",
                        "magnetic_noise_variance",
                        "magnetic_gate",
                        "heading_noise",
                        "heading_acceleration_limit",
                        "field_strength_tolerance",
                        "field_inclination_tolerance",
                        "bias_force_limit",
                        "bias_rate_limit",
                        "bias_decay_time",
                        "accelerometer_bias_limit",
                        "gyroscope_bias_limit",
                        "gnss_checks",
                        "minimum_satellites",
                        "gnss_health_time_us",
                        "magnetic_checks",
                        "accelerometer_bias_learning",
                        "gyroscope_bias_learning",
                        "gnss_spacing_us"};

struct Dictionary
{
    double values[32];
    std::uint32_t present;
    bool unknown;
    std::uint64_t identity;
} dictionary;

struct Settings
{
    std::uint32_t remaining{dictionary.present};

    bool empty() const { return remaining == 0 && !dictionary.unknown; }
};

Settings read_settings(Path) { return {}; }

std::uint64_t settings_identity(Path) { return dictionary.identity; }

double take(Settings & settings, char const * name)
{
    for (unsigned i = 0; i < 32; ++i)
    {
        if (::strcmp(name, names[i]) == 0)
        {
            auto const mask = std::uint32_t(1) << i;
            if (!(settings.remaining & mask))
            {
                throw ReplayFailure{};
            }
            settings.remaining &= ~mask;
            return dictionary.values[i];
        }
    }
    __ESBMC_assert(false, "Configuration requests only the independently declared settings keys");
    throw ReplayFailure{};
}

#include "replay_metadata.inc"
#include "replay_timestamp.inc"

} // namespace

namespace std::filesystem
{
using path = Path;
}

namespace
{
#if defined(FORMAL_ESKF_CALLER_NATIVE_BINDINGS)
#include "replay_configuration_native.inc"
#else
#include "replay_configuration_projected.inc"
#endif

bool same(double a, double b) { return a == b && (a != 0. || std::signbit(a) == std::signbit(b)); }
} // namespace

extern "C" void verify_replay_configuration(Dictionary input, bool kitti_prior)
{
    dictionary = input;
    // These are successful scalar-parser domains, separately checked by the
    // metadata profile. Missing/unknown settings remain arbitrary failures.
    for (unsigned i = 0; i < 32; ++i)
    {
        __ESBMC_assume(std::isfinite(dictionary.values[i]));
    }
    for (unsigned i : {0U, 1U, 2U, 29U, 30U})
    {
        __ESBMC_assume(dictionary.values[i] == 0. || dictionary.values[i] == 1.);
    }
    for (unsigned i : {25U, 26U, 27U, 28U, 31U})
    {
        __ESBMC_assume(std::trunc(dictionary.values[i]) == dictionary.values[i]);
    }
    __ESBMC_assume(dictionary.values[25] >= 0 && dictionary.values[25] <= 1023 && dictionary.values[26] >= 1 &&
                   dictionary.values[26] <= 255 && dictionary.values[27] >= 1 &&
                   dictionary.values[27] < 9007199254740992. && dictionary.values[28] >= 0 &&
                   dictionary.values[28] <= 7 && dictionary.values[31] >= 10000 && dictionary.values[31] <= 10000000);
    bool failed = false;
    try
    {
        auto const c = configuration({}, kitti_prior);
        auto const & p = c.parameters;
        auto const & s = p.settings;
        __ESBMC_assert(p.configuration_id == dictionary.identity && c.model_provider == bool(dictionary.values[0]) &&
                           c.magnetic.model_heading == bool(dictionary.values[1]) &&
                           c.magnetic.saved_heading == bool(dictionary.values[2]) &&
                           same(c.magnetic.declination, dictionary.values[3]),
                       "Replay forwards configuration identity and magnetic provider/reference policy");
        double const values[] = {s.gnss.gate_sigma,
                                 s.gnss.minimum_position_noise_m,
                                 s.gnss.minimum_velocity_noise_m_s,
                                 s.gnss.maximum_position_noise_m,
                                 p.gnss_quality.maximum_pdop,
                                 p.gnss_quality.maximum_horizontal_accuracy,
                                 p.gnss_quality.maximum_vertical_accuracy,
                                 p.gnss_quality.maximum_speed_accuracy,
                                 p.gnss_quality.maximum_horizontal_drift,
                                 p.gnss_quality.maximum_vertical_drift,
                                 s.magnetic.noise_variance,
                                 s.magnetic.gate_sigma,
                                 s.magnetic.heading_noise_rad,
                                 s.magnetic.acceleration_limit_m_s2,
                                 s.magnetic.field.strength_tolerance,
                                 s.magnetic.field.inclination_tolerance,
                                 p.bias_learning.maximum_specific_force,
                                 p.bias_learning.maximum_angular_rate,
                                 p.bias_learning.decay_time_constant,
                                 s.bias_limits.accelerometer,
                                 s.bias_limits.gyroscope};
        for (unsigned i = 0; i < 21; ++i)
        {
            __ESBMC_assert(same(values[i], dictionary.values[i + 4]),
                           "Every named numerical setting reaches its independent destination");
        }
        auto const & flags = p.gnss_quality.enabled_checks;
        bool const bits[] = {flags.b0, flags.b1, flags.b2, flags.b3, flags.b4,
                             flags.b5, flags.b6, flags.b7, flags.b8, flags.b9};
        unsigned const mask = unsigned(dictionary.values[25]);
        for (unsigned i = 0; i < 10; ++i)
        {
            __ESBMC_assert(bits[i] == bool(mask & (1U << i)), "Replay retains all ten GNSS quality control bits");
        }
        __ESBMC_assert(p.gnss_quality.minimum_satellites == unsigned(dictionary.values[26]) &&
                           p.gnss_quality.minimum_health_time_us == std::uint64_t(dictionary.values[27]) &&
                           s.magnetic.checks.strength == bool(unsigned(dictionary.values[28]) & 1) &&
                           s.magnetic.checks.inclination == bool(unsigned(dictionary.values[28]) & 2) &&
                           s.magnetic.checks.force_model == bool(unsigned(dictionary.values[28]) & 4) &&
                           p.bias_learning.accelerometer_enabled == bool(dictionary.values[29]) &&
                           p.bias_learning.gyroscope_enabled == bool(dictionary.values[30]) &&
                           same(p.height.bias_limits.accelerometer, s.bias_limits.accelerometer) &&
                           same(p.height.bias_limits.gyroscope, s.bias_limits.gyroscope),
                       "Replay quality, field checks and height bias limits retain their settings");
        if (kitti_prior)
        {
            auto const & t = p.observation_timing.imu;
            __ESBMC_assert(t.filter_interval_us == 10000 && t.minimum_period_us == 2000 &&
                               t.maximum_period_us == 50000 && t.maximum_interval_us == 50000 &&
                               t.gap_tolerance_us == 200 && t.maximum_age_us == 100000 && t.maximum_lag_us == 5000000 &&
                               t.gnss_arrival_age_us == 150000 && t.magnetic_arrival_age_us == 90000 &&
                               t.barometer_arrival_age_us == 100000 && p.output.timing == t,
                           "KITTI forwards every declared IMU bound to both observation and output histories");
            __ESBMC_assert(p.observation_timing.gnss_spacing_us == unsigned(dictionary.values[31]) &&
                               p.observation_timing.magnetic_spacing_us == 1000000 &&
                               p.observation_timing.barometer_spacing_us == 1000000 &&
                               p.output.nominal_interval_s == 0.01 && p.settings.imu.nominal_interval_s == 0.01 &&
                               c.timing.filter_interval_us == 10000,
                           "KITTI timing overrides remain restricted to its explicit profile");
        }
    }
    catch (...)
    {
        failed = true;
    }
    std::uint32_t const expected = kitti_prior ? UINT32_MAX : 0x7fffffffU;
    __ESBMC_assert(failed == (dictionary.present != expected || dictionary.unknown),
                   "Replay rejects missing and leftover settings instead of silently accepting typos");
}
