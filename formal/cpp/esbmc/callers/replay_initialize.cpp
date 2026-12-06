// SPDX-License-Identifier: BSD-3-Clause
// Actual initialization segment, under decoded-file and session entry contracts.
#include <array>
#include <cmath>
#include <cstdint>
#include "../support.hpp"
extern bool nondet_bool();
extern double nondet_double();
extern std::uint64_t nondet_time();

namespace
{
struct ReplayFailure
{
};

using Backend = formal_eskf::verification::FixedArrayLinalg<double>;
using Vector = formal_eskf::linalg::Vector<Backend, 3>;

Vector vector3(double x, double y, double z) { return Vector::from_row_major({x, y, z}); }

bool same(double a, double b)
{
    return (a == b && (a != 0. || std::signbit(a) == std::signbit(b))) || (std::isnan(a) && std::isnan(b));
}

struct Path
{
};

Path operator/(Path, char const *) { return {}; }

struct Input
{
    unsigned reads{};
};

struct Parameters
{
    struct Estimator
    {
        double minimum_quaternion_norm{}, quaternion_squared_norm_tolerance{};
    } estimator;

    unsigned session_id{};
};

struct Controls
{
    bool startup{}, timing{}, gravity{}, magnetic{}, positions{}, quaternion{}, navigation{};
    bool prior_exists{}, first_row{}, second_row{};
    double row[21];
    unsigned calls{}, normalizations{}, seeds{}, file_reads{}, existence_reads{};
    std::uint64_t first_time{};
} controls;

struct Initial
{
    struct Attitude
    {
        unsigned q_nb{};
        std::array<double, 3> variance_n{};
    } attitude;

    struct Position
    {
        double latitude_deg{}, longitude_deg{}, height_ellipsoid_m{};
    } position;

    double altitude_msl_m{};
    Vector velocity_n;
    std::array<double, 3> position_variance_n{}, velocity_variance_n{};
};

struct Configuration
{
    Parameters parameters;
    unsigned timing{}, magnetic{};
} expected;

struct Session
{
    using InitialNavigation = Initial;

    struct quaternion_type
    {
        static bool from_coefficients(double q0, double q1, double q2, double q3, double minimum, unsigned & q)
        {
            ++controls.normalizations;
            __ESBMC_assert(same(q0, controls.row[1]) && same(q1, controls.row[2]) && same(q2, controls.row[3]) &&
                               same(q3, controls.row[4]) &&
                               same(minimum, expected.parameters.estimator.minimum_quaternion_norm),
                           "KITTI prior normalization receives scalar-first coefficients and configured threshold");
            q = 73;
            return controls.quaternion;
        }
    };

    explicit Session(Parameters const & parameters)
    {
        __ESBMC_assert(parameters.session_id == 1 &&
                           same(parameters.estimator.minimum_quaternion_norm,
                                expected.parameters.estimator.minimum_quaternion_norm) &&
                           same(parameters.estimator.quaternion_squared_norm_tolerance,
                                expected.parameters.estimator.quaternion_squared_norm_tolerance),
                       "Replay sets its session identity without replacing numerical thresholds");
    }

    bool startup_valid() const { return controls.startup; }

    bool configure_timing(unsigned value)
    {
        __ESBMC_assert(controls.calls++ == 0 && value == expected.timing, "Timing configuration is forwarded first");
        return controls.timing;
    }

    bool configure_gravity(bool value)
    {
        __ESBMC_assert(controls.calls++ == 1 && value, "Replay enables gravity after timing");
        return controls.gravity;
    }

    bool configure_magnetic(unsigned value)
    {
        __ESBMC_assert(controls.calls++ == 2 && value == expected.magnetic,
                       "Replay forwards magnetic policy after gravity");
        return controls.magnetic;
    }

    bool configure_sensor_positions(unsigned value)
    {
        __ESBMC_assert(controls.calls++ == 3 && value == 0, "Replay explicitly supplies zero sensor offsets");
        return controls.positions;
    }

    struct Imu
    {
        std::uint64_t time_us;
        unsigned identity;
    };

    bool initialize_navigation(Initial const & prior, Imu const & imu, std::uint64_t now, unsigned context)
    {
        ++controls.seeds;
        __ESBMC_assert(controls.calls == 4 && controls.normalizations == 1 && prior.attitude.q_nb == 73 &&
                           imu.time_us == controls.first_time && imu.identity == 42 && now == controls.first_time &&
                           context == 0,
                       "One KITTI seed uses the first real IMU endpoint with no fabricated context");
        for (unsigned i = 0; i < 3; ++i)
        {
            __ESBMC_assert(same(prior.attitude.variance_n[i], controls.row[5 + i]) &&
                               same(prior.velocity_n(i), controls.row[12 + i]) &&
                               same(prior.position_variance_n[i], controls.row[15 + i]) &&
                               same(prior.velocity_variance_n[i], controls.row[18 + i]),
                           "All prior attitude/position/velocity variances and NED velocities are forwarded");
        }
        __ESBMC_assert(same(prior.position.latitude_deg, controls.row[8]) &&
                           same(prior.position.longitude_deg, controls.row[9]) &&
                           same(prior.position.height_ellipsoid_m, controls.row[10]) &&
                           same(prior.altitude_msl_m, controls.row[11]),
                       "Prior latitude/longitude, ellipsoid and MSL fields remain distinct");
        return controls.navigation;
    }
};

Input open_csv(Path, char const *) { return {}; }

bool read_row(Input & in, std::array<double, 21> & row)
{
    ++controls.file_reads;
    bool const available = in.reads++ == 0 ? controls.first_row : controls.second_row;
    if (!available)
    {
        return false;
    }
    for (unsigned i = 0; i < 21; ++i)
    {
        if (!std::isfinite(controls.row[i]))
        {
            throw ReplayFailure{};
        }
        row[i] = controls.row[i];
    }
    return true;
}

void check_status(bool success, char const *, std::uint64_t)
{
    if (!success)
    {
        throw ReplayFailure{};
    }
}

#include "replay_timestamp.inc"
} // namespace

namespace std
{
namespace filesystem
{
bool exists(Path)
{
    ++controls.existence_reads;
    return controls.prior_exists;
}
} // namespace filesystem

template <typename T> struct formal_eskf_replay_owner
{
    T value;

    T * operator->() { return &value; }
};

template <typename T> formal_eskf_replay_owner<T> formal_eskf_replay_make_unique(Parameters const & parameters)
{
    return {T(parameters)};
}
} // namespace std

namespace
{
void initialize(Configuration const & config, bool kitti_prior)
{
    Path input;

    struct Stream
    {
        Session::Imu sample;

        auto const & front() const { return sample; }
    } imu{{controls.first_time, 42}};

#define make_unique formal_eskf_replay_make_unique
#include "replay_initialize.inc"
#undef make_unique
}
} // namespace

extern "C" void verify_replay_initialize(Controls supplied, Configuration config, bool kitti_prior)
{
    controls = supplied;
    expected = config;
    controls.calls = controls.normalizations = controls.seeds = controls.file_reads = controls.existence_reads = 0;
    __ESBMC_assume(controls.first_time > 0 && controls.first_time < (1ULL << 53));
    bool failed = false;
    try
    {
        initialize(config, kitti_prior);
    }
    catch (...)
    {
        failed = true;
    }
    bool const configured =
        controls.startup && controls.timing && controls.gravity && controls.magnetic && controls.positions;
    __ESBMC_assert(controls.calls ==
                       (controls.startup
                            ? 1 + unsigned(controls.timing) + unsigned(controls.timing && controls.gravity) +
                                  unsigned(controls.timing && controls.gravity && controls.magnetic)
                            : 0),
                   "Startup configuration stops at the first failure");
    if (!kitti_prior)
    {
        __ESBMC_assert(failed == (!configured || controls.prior_exists) && controls.file_reads == 0 &&
                           controls.seeds == 0 && controls.existence_reads == unsigned(configured),
                       "Standard replay cannot consume an external navigation prior");
    }
    else
    {
        bool finite = true;
        for (unsigned i = 0; i < 21; ++i)
        {
            finite = finite && std::isfinite(controls.row[i]);
        }
        bool const epoch = std::isfinite(controls.row[0]) && controls.row[0] >= 1 &&
                           controls.row[0] < 9007199254740992. && std::trunc(controls.row[0]) == controls.row[0] &&
                           controls.row[0] == double(controls.first_time);
        // first_time is the already admitted IMU timestamp (< 2^53).

        double const norm = controls.row[1] * controls.row[1] + controls.row[2] * controls.row[2] +
                            controls.row[3] * controls.row[3] + controls.row[4] * controls.row[4];
        bool const norm_ok = !(std::abs(norm - 1.) > config.parameters.estimator.quaternion_squared_norm_tolerance);
        bool const normalized = configured && controls.first_row && finite && epoch;
        bool const seeded = normalized && controls.quaternion && norm_ok && !controls.second_row;
        __ESBMC_assert(controls.normalizations == unsigned(normalized) && controls.seeds == unsigned(seeded) &&
                           controls.existence_reads == 0 && failed == !(seeded && controls.navigation),
                       "KITTI requires one finite same-epoch unit prior and successful session admission");
    }
}
