// SPDX-License-Identifier: BSD-3-Clause
// Complete reader bodies at an arbitrary append boundary. CSV decoding,
// immutable prefix storage and allocation remain explicit host contracts.
#include "../support.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <formal_eskf/runtime/history/observation_history.hpp>
#ifndef FORMAL_ESKF_PROOF_INPUT_PART
#define FORMAL_ESKF_PROOF_INPUT_PART -1
#endif
extern double nondet_double();
extern bool nondet_bool();
extern std::uint64_t nondet_time();

namespace
{
struct ReplayFailure
{
};

using Backend = formal_eskf::verification::FixedArrayLinalg<double>;
using Vector = formal_eskf::linalg::Vector<Backend, 3>;
using History = formal_eskf::runtime::ObservationHistory<Backend, 1024, 128, 4096, 16>;

struct Session
{
    using ImuInput = formal_eskf::runtime::ImuInput<Backend>;
};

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

Input open_csv(Path, char const *) { return {}; }

struct Rows
{
    double values[18];
    bool available;
    std::uint64_t prefix_count, previous_time;
    bool nonfinite_allowed;
} rows;

template <std::size_t N> bool read_row(Input & input, std::array<double, N> & row, bool allow_non_finite = false)
{
    __ESBMC_assert(allow_non_finite == rows.nonfinite_allowed, "Replay preserves each CSV non-finite admission policy");
    if (input.reads++ != 0 || !rows.available)
    {
        return false;
    }
    for (std::size_t i = 0; i < N; ++i)
    {
        if (!allow_non_finite && !std::isfinite(rows.values[i]))
        {
            throw ReplayFailure{};
        }
        row[i] = rows.values[i];
    }
    return true;
}

std::uint64_t time_of(Session::ImuInput const & v) { return v.time_us; }

std::uint64_t time_of(History::LandState const & v) { return v.time_us; }

std::uint64_t time_of(History::GnssSample const & v) { return v.stamp.time_us; }

std::uint64_t time_of(History::MagneticSample const & v) { return v.stamp.time_us; }

void set_time(Session::ImuInput & v, std::uint64_t t) { v.time_us = t; }

void set_time(History::LandState & v, std::uint64_t t) { v.time_us = t; }

void set_time(History::GnssSample & v, std::uint64_t t) { v.stamp.time_us = t; }

void set_time(History::MagneticSample & v, std::uint64_t t) { v.stamp.time_us = t; }
} // namespace

namespace std
{
template <typename T> struct formal_eskf_replay_records
{
    std::uint64_t count{rows.prefix_count};
    T previous{}, appended{};
    unsigned pushes{};

    formal_eskf_replay_records() { set_time(previous, rows.previous_time); }

    bool empty() const { return count == 0; }

    T const & back() const
    {
        __ESBMC_assert(count > 0 && pushes == 0, "Reader examines the last immutable prefix record before append");
        return previous;
    }

    void push_back(T const & value)
    {
        __ESBMC_assert(pushes == 0, "One arbitrary reader step appends at most one decoded row");
        if (count == UINT64_MAX)
        {
            throw ReplayFailure{};
        }
        appended = value;
        ++pushes;
        ++count;
    }
};
} // namespace std

namespace
{
#define vector formal_eskf_replay_records
#include "replay_timestamp.inc"
#include "replay_metadata.inc"
#include "replay_source.inc"

std::vector<Session::ImuInput> read_imu(Path input)
{
#if defined(FORMAL_ESKF_CALLER_NATIVE_BINDINGS)
#include "replay_read_imu_native.inc"
#else
#include "replay_read_imu.inc"
#endif
}

std::vector<History::GnssSample> read_gnss(Path input)
{
#if defined(FORMAL_ESKF_CALLER_NATIVE_BINDINGS)
#include "replay_read_gnss_native.inc"
#else
#include "replay_read_gnss.inc"
#endif
}

std::vector<History::MagneticSample> read_magnetic(Path input)
{
#if defined(FORMAL_ESKF_CALLER_NATIVE_BINDINGS)
#include "replay_read_magnetic_native.inc"
#else
#include "replay_read_magnetic.inc"
#endif
}

std::vector<History::LandState> read_land(Path input)
{
#if defined(FORMAL_ESKF_CALLER_NATIVE_BINDINGS)
#include "replay_read_land_native.inc"
#else
#include "replay_read_land.inc"
#endif
}

#undef vector

bool integer(double value, double lo, double hi)
{
    return std::isfinite(value) && value >= lo && value <= hi && std::trunc(value) == value;
}

bool valid_time(double value) { return integer(value, 1., 9007199254740991.); }

bool appendable()
{
    return rows.prefix_count < UINT64_MAX && (rows.prefix_count == 0 || rows.values[0] > double(rows.previous_time));
}

void domain(Rows input, bool allow_non_finite)
{
    rows = input;
    rows.nonfinite_allowed = allow_non_finite;
    // Inductive prefix comes from timestamp() and strictly ordered prior steps.
    __ESBMC_assume(rows.prefix_count == 0 || (rows.previous_time > 0 && rows.previous_time < (1ULL << 53)));
}

template <typename T> void storage_frame(std::formal_eskf_replay_records<T> const & result)
{
    __ESBMC_assert(result.pushes == unsigned(rows.available) &&
                       result.count == rows.prefix_count + unsigned(rows.available) &&
                       time_of(result.previous) == rows.previous_time,
                   "Reader appends exactly the admitted row and retains the immutable prefix");
}
} // namespace

extern "C" void verify_replay_integrality(double value)
{
    __ESBMC_assert((std::isfinite(value) && std::floor(value) == value) ==
                       (std::isfinite(value) && std::trunc(value) == value),
                   "Finite integral domain is independent of floor versus truncation characterization");
}

extern "C" void verify_replay_metadata(double value, int low, int high)
{
    __ESBMC_assume(low <= high);
    bool failed = false;
    int result{};
    try
    {
        result = metadata_integer(value, low, high);
    }
    catch (...)
    {
        failed = true;
    }
    __ESBMC_assert(failed == !integer(value, low, high) && (failed || double(result) == value),
                   "Metadata rejects non-integral/non-finite/out-of-range values before narrowing");
    failed = false;
    std::uint64_t time{};
    try
    {
        time = timestamp(value);
    }
    catch (...)
    {
        failed = true;
    }
    __ESBMC_assert(failed == !valid_time(value) && (failed || double(time) == value),
                   "Timestamp preserves exact positive microseconds below two to the fifty-third");
    failed = false;
    std::uint32_t source{};
    try
    {
        source = source_id(value);
    }
    catch (...)
    {
        failed = true;
    }
    __ESBMC_assert(failed == !integer(value, 0, UINT32_MAX) && (failed || double(source) == value),
                   "Source identity is checked before the uint32 conversion");
}

extern "C" void verify_replay_imu(Rows input)
{
    domain(input, false);
    bool row_valid = valid_time(rows.values[0]) && integer(rows.values[1], 1, 50000) &&
                     integer(rows.values[2], 1, 50000) && integer(rows.values[9], -1, 7) &&
                     integer(rows.values[10], 0, UINT32_MAX) && integer(rows.values[11], 0, UINT32_MAX) &&
                     integer(rows.values[12], 0, 255) && integer(rows.values[13], 0, 255);
    for (unsigned i = 3; i < 9; ++i)
    {
        row_valid = row_valid && std::isfinite(rows.values[i]);
    }
    bool failed = false;
    try
    {
        auto const result = read_imu({});
        storage_frame(result);
        if (rows.available)
        {
            auto const & s = result.appended;
#if FORMAL_ESKF_PROOF_INPUT_PART <= 1
            __ESBMC_assert(s.time_us == std::uint64_t(rows.values[0]) &&
                               s.angular_period_us == std::uint32_t(rows.values[1]) &&
                               s.acceleration_period_us == std::uint32_t(rows.values[2]),
                           "Replay IMU retains separate integration intervals and endpoint");
#endif
            for (unsigned i = 0; i < 3; ++i)
            {
                if (FORMAL_ESKF_PROOF_INPUT_PART != -1 && FORMAL_ESKF_PROOF_INPUT_PART != int(i) + 2)
                {
                    continue;
                }
                __ESBMC_assert(
                    same(s.delta_angle_b(i), rows.values[6 + i] * (double(s.angular_period_us) * 1e-6)) &&
                        same(s.delta_velocity_b(i), rows.values[3 + i] * (double(s.acceleration_period_us) * 1e-6)),
                    "Replay converts FRD rates to increments using each sensor's own duration");
            }
#if FORMAL_ESKF_PROOF_INPUT_PART == -1 || FORMAL_ESKF_PROOF_INPUT_PART == 1
            __ESBMC_assert(s.accelerometer_clipping_available == (rows.values[9] >= 0) &&
                               s.accelerometer_clipping == unsigned(rows.values[9] < 0 ? 0 : rows.values[9]) &&
                               s.source.accelerometer_id == std::uint32_t(rows.values[10]) &&
                               s.source.gyroscope_id == std::uint32_t(rows.values[11]) &&
                               s.source.accelerometer_calibration == unsigned(rows.values[12]) &&
                               s.source.gyroscope_calibration == unsigned(rows.values[13]),
                           "Replay preserves clipping availability and both device/calibration identities");
#endif
        }
    }
    catch (...)
    {
        failed = true;
    }
#if FORMAL_ESKF_PROOF_INPUT_PART <= 0
    __ESBMC_assert(failed == (rows.available ? !row_valid || !appendable() : rows.prefix_count == 0),
                   "IMU rejects invalid/unordered input and empty streams without synthesizing samples");
#else
    (void)failed;
    (void)row_valid;
#endif
}

extern "C" void verify_replay_gnss(Rows input)
{
    domain(input, true);
    bool const valid = valid_time(rows.values[0]) && integer(rows.values[1], 0, UINT32_MAX) &&
                       integer(rows.values[14], 0, 255) && integer(rows.values[15], 0, 255) &&
                       integer(rows.values[16], 0, 1) && integer(rows.values[17], 0, 1);
    bool failed = false;
    try
    {
        auto const result = read_gnss({});
        storage_frame(result);
        if (rows.available)
        {
            auto const & s = result.appended;
            __ESBMC_assert(s.stamp.time_us == std::uint64_t(rows.values[0]) &&
                               s.stamp.source.device_id == std::uint32_t(rows.values[1]) &&
                               same(s.latitude_deg, rows.values[2]) && same(s.longitude_deg, rows.values[3]) &&
                               same(s.altitude_msl_m, rows.values[4]) && same(s.altitude_ellipsoid_m, rows.values[5]),
                           "Replay retains raw GNSS identity, latitude/longitude and distinct MSL/ellipsoid heights");
            for (unsigned i = 0; i < 3; ++i)
            {
                __ESBMC_assert(same(s.velocity_n(i), rows.values[6 + i]), "Replay retains all NED Doppler velocities");
            }
            __ESBMC_assert(
                same(s.horizontal_accuracy_m, rows.values[9]) && same(s.vertical_accuracy_m, rows.values[10]) &&
                    same(s.speed_accuracy_m_s, rows.values[11]) && same(s.hdop, rows.values[12]) &&
                    same(s.vdop, rows.values[13]) && s.fix_type == unsigned(rows.values[14]) &&
                    s.satellites == unsigned(rows.values[15]) && s.velocity_valid == bool(rows.values[16]) &&
                    s.spoofed == bool(rows.values[17]),
                "Replay does not invent or drop GNSS quality metadata, including non-finite numerical fields");
        }
    }
    catch (...)
    {
        failed = true;
    }
    __ESBMC_assert(failed == (rows.available && (!valid || !appendable())),
                   "GNSS rejects invalid metadata/disorder; empty stream is permitted");
}

extern "C" void verify_replay_magnetic(Rows input)
{
    domain(input, true);
    bool const valid =
        valid_time(rows.values[0]) && integer(rows.values[1], 0, UINT32_MAX) && integer(rows.values[2], 0, 255);
    bool failed = false;
    try
    {
        auto const result = read_magnetic({});
        storage_frame(result);
        if (rows.available)
        {
            auto const & s = result.appended;
            __ESBMC_assert(s.stamp.time_us == std::uint64_t(rows.values[0]) &&
                               s.stamp.source.device_id == std::uint32_t(rows.values[1]) &&
                               s.stamp.source.calibration_count == unsigned(rows.values[2]),
                           "Replay magnetic provenance remains attached to its raw endpoint");
            for (unsigned i = 0; i < 3; ++i)
            {
                __ESBMC_assert(same(s.field_b(i), rows.values[3 + i]),
                               "Replay keeps supplied microtesla without a second conversion");
            }
        }
    }
    catch (...)
    {
        failed = true;
    }
    __ESBMC_assert(failed == (rows.available && (!valid || !appendable())),
                   "Magnetic metadata/disorder rejection preserves optional empty stream");
}

extern "C" void verify_replay_land(Rows input)
{
    domain(input, false);
    bool const valid = valid_time(rows.values[0]) && integer(rows.values[1], 0, 1) && integer(rows.values[2], -1, 1);
    bool failed = false;
    try
    {
        auto const result = read_land({});
        storage_frame(result);
        if (rows.available)
        {
            auto const & s = result.appended;
            __ESBMC_assert(s.time_us == std::uint64_t(rows.values[0]) && s.known && s.landed == bool(rows.values[1]) &&
                               s.at_rest == (rows.values[2] == 1.) && !s.in_ground_effect,
                           "Replay land input does not claim rest for unknown metadata or fabricate ground effect");
        }
    }
    catch (...)
    {
        failed = true;
    }
    __ESBMC_assert(failed == (rows.available && (!valid || !appendable())),
                   "Land context validates metadata and monotone endpoints");
}
